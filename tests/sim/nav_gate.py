"""Navigation gate: autonomous point-to-point navigation of the simulated B2 through the stack
(sighthound_bringup: adapter, odometry, map -> odom, Nav2). Goals are drawn from the map's free
space, at least CLEARANCE_M from anything and reachable from the start; each is sent to Nav2's
NavigateToPose and scored against the simulator's truth. Run in the stack container while the
simulator and the bringup run (tests/sim/run.sh <world> <seconds> nav):

    python3 tests/sim/nav_gate.py data/sim/runs/<name> [goals]

Writes nav.json (the odometry's drift at rest; per goal the map's and the odometry's error
against truth; pass per check) and trace.csv (the velocity chain); exits 1 on a failed check.
Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import SaveMap
from tf2_ros import Buffer, TransformListener
from unitree_api.msg import Request

#: Goals keep this far from occupied cells, m: the footprint's half-diagonal and more
#: (GATE_CLEARANCE_M tighter, for goals near ladders and walls). Unknown cells do not count: a
#: fresh map leaves gaps between the far rays.
CLEARANCE_M = float(os.environ.get('GATE_CLEARANCE_M', '1.0'))
#: Nav2's tree for every goal (GATE_BT: a path, or package://sighthound_navigation/config/
#: navigate_to_position.xml for the stations' walk); empty for bt_navigator's default.
BEHAVIOR_TREE = os.environ.get('GATE_BT', '')
#: Goals to walk to instead of drawn ones (GATE_GOAL_POSES: "x,y,yaw;x,y,yaw", map frame, m and
#: rad), for a test of a given move such as a goal behind the robot.
GOAL_POSES = [
    tuple(float(v) for v in p.split(','))
    for p in os.environ.get('GATE_GOAL_POSES', '').split(';')
    if p
]
#: Goals are drawn once the map has this much free space, m^2.
MIN_FREE_M2 = 20.0
#: A goal counts as reached within this of the truth, m (Nav2's goal tolerance is 0.3 m).
REACHED_M = 0.45
#: Per goal, simulated seconds.
GOAL_TIMEOUT_S = 120.0
#: The gate: share of goals reached, and the largest error of the map pose against truth, m.
MIN_SUCCESS = 0.8
MAX_MAP_ERROR_M = 0.5
SEED = 7
#: Standing still before the first turn, simulated seconds: the odometry's drift at rest
#: (GATE_REST_S overrides it, e.g. 0 for a video).
REST_S = float(os.environ.get('GATE_REST_S', '60'))
#: The map pose and the truth are sampled this often while driving, simulated seconds.
SAMPLE_S = 0.5
#: A localization run may start AMCL off the robot's pose (GATE_INITIAL_POSE="x,y,yaw" in the map,
#: m and rad); after the first turn it must be back at the map's origin, where the mapping run
#: started, within these, m and rad. From 0.58 m and 11.5 deg off, one turn brought AMCL to
#: 0.11 m and 3.2 deg (it updates every 0.1 rad turned), and it kept closing while walking.
MAX_START_ERROR_M = 0.2
MAX_START_YAW_RAD = math.radians(5.0)


def tree_path(tree: str) -> str:
    """Return a tree's file: package://<package>/<path> resolved in the package's share, as
    sighthound_orchestration's NavigateToPose does (bt_navigator takes only paths)."""
    if not tree.startswith('package://'):
        return tree
    package, _, rest = tree.removeprefix('package://').partition('/')
    return str(Path(get_package_share_directory(package)) / rest)


class Gate(Node):
    """Reads the map, the truth and TF; sends goals."""

    def __init__(self) -> None:
        super().__init__(
            'nav_gate',
            parameter_overrides=[
                rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)
            ],
        )
        self.map: OccupancyGrid | None = None
        self.truth: Odometry | None = None
        self.sim_s: float | None = None
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), latched)
        self.create_subscription(
            Odometry, '/sim/ground_truth/odom', lambda m: setattr(self, 'truth', m), 10
        )
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.scan: LaserScan | None = None
        self.create_subscription(
            LaserScan,
            '/scan',
            lambda m: setattr(self, 'scan', m),
            rclpy.qos.qos_profile_sensor_data,
        )
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin = ActionClient(self, Spin, 'spin')

    def on_clock(self, msg: Clock) -> None:
        self.sim_s = msg.clock.sec + msg.clock.nanosec * 1e-9

    def spin_until(self, done, wall_limit_s: float) -> bool:
        start = time.monotonic()
        while not done() and time.monotonic() - start < wall_limit_s:
            rclpy.spin_once(self, timeout_sec=0.05)
        return done()

    def pose_in(self, frame: str) -> tuple[float, float, float] | None:
        """The robot's base_footprint in a frame (x, y, yaw), or None."""
        try:
            t = self.tf.lookup_transform(frame, 'base_footprint', rclpy.time.Time())
        except Exception:  # noqa: BLE001 - TF not there yet
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def truth_xy(self) -> np.ndarray:
        p = self.truth.pose.pose.position
        return np.array([p.x, p.y])

    def truth_yaw(self) -> float:
        q = self.truth.pose.pose.orientation
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def truth_aligned(self, frame: str):
        """Return a function giving the truth's x, y in a frame, aligned where both are now."""
        start, truth0 = self.pose_in(frame), self.truth_xy()
        rotation = start[2] - self.truth_yaw()
        c, s = math.cos(rotation), math.sin(rotation)

        def truth_in() -> np.ndarray:
            d = self.truth_xy() - truth0
            return np.array(start[:2]) + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

        return truth_in

    def error_in(self, frame: str, truth_in) -> float:
        """The distance between where a frame puts the robot and the aligned truth, m."""
        here = self.pose_in(frame)
        return round(float(np.linalg.norm(np.array(here[:2]) - truth_in())), 3)

    def tilted(self) -> bool:
        q = self.truth.pose.pose.orientation
        return 1.0 - 2.0 * (q.x * q.x + q.y * q.y) < math.cos(0.6)


class Trace:
    """The velocity chain over a run, for trace.csv: Nav2's command (/cmd_vel_raw), the collision
    monitor's (/cmd_vel), the adapter's Move to the sport API, and the truth's motion.

    Args:
        g: The gate's node, which the subscriptions are made on.
    """

    def __init__(self, g: Gate) -> None:
        self.g = g
        #: (simulation time s, source, vx m/s, vy m/s, wz rad/s, roll rad, pitch rad)
        self.rows: list[tuple] = []
        for topic, source in (('/cmd_vel_raw', 'nav2'), ('/cmd_vel', 'monitor')):
            g.create_subscription(
                Twist,
                topic,
                lambda m, s=source: self.add(s, m.linear.x, m.linear.y, m.angular.z),
                10,
            )
        g.create_subscription(Request, '/api/sport/request', self.on_request, 10)
        g.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_truth, 10)

    def add(
        self,
        source: str,
        vx: float,
        vy: float,
        wz: float,
        roll: float = math.nan,
        pitch: float = math.nan,
    ) -> None:
        if self.g.sim_s is not None:
            self.rows.append((round(self.g.sim_s, 3), source, vx, vy, wz, roll, pitch))

    def on_request(self, msg: Request) -> None:
        if msg.header.identity.api_id == 1008:  # Move
            params = json.loads(msg.parameter)
            self.add('adapter', params.get('x', 0.0), params.get('y', 0.0), params.get('z', 0.0))

    def on_truth(self, msg: Odometry) -> None:
        q, v, w = msg.pose.pose.orientation, msg.twist.twist.linear, msg.twist.twist.angular
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.add('truth', v.x, v.y, w.z, roll, pitch)

    def write(self, path: Path) -> None:
        lines = ['t_s,source,vx,vy,wz,roll,pitch']
        lines += [
            ','.join(f'{v:.4f}' if isinstance(v, float) else str(v) for v in row)
            for row in self.rows
        ]
        path.write_text('\n'.join(lines) + '\n')


def turn_once(g: Gate) -> str:
    """Turn the robot a full circle with Nav2's Spin; return 'done', 'failed' or 'rejected'.

    Nav2's action servers exist before the lifecycle manager activates them and reject goals
    until then, so the goal is sent again until one is accepted (at most 60 s).
    """
    turn = Spin.Goal()
    turn.target_yaw = 2.0 * math.pi
    turn.time_allowance.sec = 90
    give_up = time.monotonic() + 60.0
    while time.monotonic() < give_up:
        sent = g.spin.send_goal_async(turn)
        g.spin_until(lambda: sent.done(), 10.0)
        if sent.done() and sent.result().accepted:
            finished = sent.result().get_result_async()
            g.spin_until(lambda: finished.done(), 300.0)
            return 'done' if finished.done() and finished.result().status == 4 else 'failed'
        g.spin_until(lambda: False, 2.0)
    return 'rejected'


def fit_se2(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return the rotation (2 x 2) and offset that best map the points b onto a (Kabsch, no scale).

    Args:
        a: Points, N x 2, m.
        b: The same points in another frame, N x 2, m.
    """
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    u, _, vt = np.linalg.svd((b - cb).T @ (a - ca))
    rotation = vt.T @ np.diag([1.0, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    return rotation, ca - rotation @ cb


def free_goals(grid: OccupancyGrid, start_xy: np.ndarray, count: int, rng) -> list[np.ndarray]:
    """Return goals (map frame, m) in free space with CLEARANCE_M, reachable from start_xy."""
    info = grid.info
    occ = np.asarray(grid.data, dtype=np.int16).reshape(info.height, info.width)
    free = (occ >= 0) & (occ < 25)
    # Clearance: erode the free cells by the clearance in cells (square neighbourhood) around
    # occupied cells.
    k = max(1, int(math.ceil(CLEARANCE_M / info.resolution)))
    safe = free.copy()
    blocked = occ >= 65
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            shifted = np.zeros_like(blocked)
            ys = slice(max(dy, 0), info.height + min(dy, 0))
            yd = slice(max(-dy, 0), info.height + min(-dy, 0))
            xs = slice(max(dx, 0), info.width + min(dx, 0))
            xd = slice(max(-dx, 0), info.width + min(-dx, 0))
            shifted[yd, xd] = blocked[ys, xs]
            safe &= ~shifted
    # Reachable: free cells connected to the robot (4-neighbour flood fill), seeded with the free
    # cells within 1.5 m: the scan leaves the robot's own cells unknown.
    ox, oy = info.origin.position.x, info.origin.position.y
    sx = int((start_xy[0] - ox) / info.resolution)
    sy = int((start_xy[1] - oy) / info.resolution)
    seen = np.zeros_like(free)
    r = int(1.5 / info.resolution)
    ys, xs = np.mgrid[
        max(sy - r, 0) : min(sy + r + 1, info.height), max(sx - r, 0) : min(sx + r + 1, info.width)
    ]
    near = ((ys - sy) ** 2 + (xs - sx) ** 2 <= r * r) & free[ys, xs]
    queue = deque(zip(ys[near].tolist(), xs[near].tolist()))
    seen[ys[near], xs[near]] = True
    if queue:
        while queue:
            y, x = queue.popleft()
            for ny, nx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                if (
                    0 <= ny < info.height
                    and 0 <= nx < info.width
                    and free[ny, nx]
                    and not seen[ny, nx]
                ):
                    seen[ny, nx] = True
                    queue.append((ny, nx))
    cells = np.argwhere(safe & seen)
    print(
        f'Map {info.width} x {info.height} at {info.resolution} m: {int(free.sum())} free, '
        f'{int(safe.sum())} with clearance, {int(seen.sum())} reachable, {len(cells)} both'
    )
    if len(cells) == 0:
        return []
    goals: list[np.ndarray] = []
    for idx in rng.permutation(len(cells)):
        y, x = cells[idx]
        xy = np.array([ox + (x + 0.5) * info.resolution, oy + (y + 0.5) * info.resolution])
        # Spread out: at least 2 m between goals and from the start.
        if np.linalg.norm(xy - start_xy) > 2.0 and all(np.linalg.norm(xy - g) > 2.0 for g in goals):
            goals.append(xy)
        if len(goals) == count:
            break
    return goals


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/sim/runs/latest')
    count = int(sys.argv[2]) if len(sys.argv) > 2 else 6
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    g = Gate()
    trace = Trace(g)
    report: dict = {'goals': []}

    def mapped() -> bool:
        if g.map is None:
            return False
        free = np.count_nonzero((np.asarray(g.map.data) >= 0) & (np.asarray(g.map.data) < 25))
        return free * g.map.info.resolution**2 >= MIN_FREE_M2

    up = g.spin_until(
        lambda: g.map is not None
        and g.truth is not None
        and g.pose_in('map') is not None
        and g.nav.wait_for_server(timeout_sec=0.1)
        and g.spin.wait_for_server(timeout_sec=0.1),
        600.0,
    )
    if not up:
        raise SystemExit('No map, truth, map -> base_footprint or Nav2 within 10 min')
    wrong_start = os.environ.get('GATE_INITIAL_POSE')
    if wrong_start:
        x, y, yaw = (float(v) for v in wrong_start.split(','))
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.pose.pose.position.x, initial.pose.pose.position.y = x, y
        initial.pose.pose.orientation.z, initial.pose.pose.orientation.w = (
            math.sin(yaw / 2),
            math.cos(yaw / 2),
        )
        initial.pose.covariance[0] = initial.pose.covariance[7] = 0.25  # 0.5 m
        initial.pose.covariance[35] = 0.07  # 0.26 rad
        g.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10).publish(initial)
        g.spin_until(lambda: False, 2.0)
        report['initial_pose'] = [x, y, yaw]
    # The odometry (odom -> base_footprint) against truth from here on: first its drift at rest.
    truth_in_odom = g.truth_aligned('odom')
    rest_from = g.sim_s
    g.spin_until(lambda: g.sim_s - rest_from >= REST_S, 3.0 * REST_S)
    report['odom_rest_drift_m'] = g.error_in('odom', truth_in_odom)
    print(f'Odometry drift over {REST_S:.0f} s at rest: {report["odom_rest_drift_m"]} m')
    # slam_toolbox adds a scan only after the robot moved, and marks a cell only once several
    # scans saw it: a full turn in place (Nav2's own Spin, through the collision monitor and the
    # adapter) fills the map around the start.
    report['spin'] = turn_once(g)
    if not g.spin_until(mapped, 120.0):
        ranges = np.asarray(g.scan.ranges if g.scan else [], dtype=float)
        finite = ranges[np.isfinite(ranges)]
        occ = np.asarray(g.map.data)
        print(
            f'Scan: {len(ranges)} beams, {len(finite)} finite, ranges '
            f'{np.percentile(finite, [0, 50, 100]).round(2).tolist() if len(finite) else []} m, '
            f'frame {g.scan.header.frame_id if g.scan else None}; map {g.map.info.width} x '
            f'{g.map.info.height}: free {int((occ == 0).sum())}, occupied {int((occ >= 65).sum())}'
        )
        latest = g.tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time()).header.stamp
        stamp = g.scan.header.stamp if g.scan else None
        print(
            f'Clock {g.sim_s:.3f} s; latest odom -> base_footprint '
            f'{latest.sec + latest.nanosec * 1e-9:.3f} s; scan '
            f'{(stamp.sec + stamp.nanosec * 1e-9) if stamp else float("nan"):.3f} s'
        )
        # GATE_HOLD_S keeps the stack up after this failure, to inspect it.
        g.spin_until(lambda: False, float(os.environ.get('GATE_HOLD_S', '0')))
        raise SystemExit(f'The map holds under {MIN_FREE_M2} m^2 of free space after a full turn')
    rng = np.random.default_rng(SEED)
    start = g.pose_in('map')
    report['start_error_m'] = round(math.hypot(start[0], start[1]), 3)
    report['start_yaw_error_deg'] = round(abs(math.degrees(start[2])), 2)
    goals = free_goals(g.map, np.array(start[:2]), count, rng)
    if GOAL_POSES:
        goals = [np.array(p[:2]) for p in GOAL_POSES]
    info = g.map.info
    np.savez_compressed(
        out / 'map_at_start.npz',
        data=np.asarray(g.map.data, dtype=np.int8).reshape(info.height, info.width),
        resolution=info.resolution,
        origin=[info.origin.position.x, info.origin.position.y],
    )
    report['start_map'] = list(start)
    report['goal_count'] = len(goals)
    # The map pose and the truth, sampled while driving: fitted against each other at the end.
    track_map, track_truth = [np.array(start[:2])], [g.truth_xy()]
    travelled_m, last_xy = 0.0, g.truth_xy()
    for k, goal_xy in enumerate(goals):
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(goal_xy[0]), float(goal_xy[1])
        # A heading of its own, so the final turn is part of every goal.
        goal_yaw = float(rng.uniform(-math.pi, math.pi))
        if GOAL_POSES:
            goal_yaw = GOAL_POSES[k][2]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = (
            math.sin(goal_yaw / 2),
            math.cos(goal_yaw / 2),
        )
        msg.behavior_tree = tree_path(BEHAVIOR_TREE)
        t0 = next_sample = g.sim_s
        send = g.nav.send_goal_async(msg)
        g.spin_until(lambda: send.done(), 30.0)
        handle = send.result() if send.done() else None
        entry: dict = {'goal_map': goal_xy.round(3).tolist()}
        if handle is None or not handle.accepted:
            entry['result'] = 'rejected'
            report['goals'].append(entry)
            continue
        done = handle.get_result_async()
        fell = False
        while not done.done() and g.sim_s - t0 < GOAL_TIMEOUT_S:
            rclpy.spin_once(g, timeout_sec=0.05)
            fell |= g.tilted()
            travelled_m += float(np.linalg.norm(g.truth_xy() - last_xy))
            last_xy = g.truth_xy()
            here = g.pose_in('map')
            if here is not None and g.sim_s >= next_sample:
                track_map.append(np.array(here[:2]))
                track_truth.append(g.truth_xy())
                next_sample = g.sim_s + SAMPLE_S
        if not done.done():
            handle.cancel_goal_async()
            entry['result'] = 'timeout'
        else:
            entry['result'] = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(
                done.result().status, 'other'
            )
        # The goal's window in trace.csv (both on the simulation clock), s.
        entry['started_s'] = round(t0, 2)
        entry['time_s'] = round(g.sim_s - t0, 1)
        entry['fell'] = fell
        # The heading once the robot has settled (the gait lags a stop), against the goal's.
        settle_from = g.sim_s
        g.spin_until(lambda: g.sim_s - settle_from >= 1.5, 10.0)
        heading = g.pose_in('map')[2] - goal_yaw
        entry['yaw_error_deg'] = round(
            abs(math.degrees(math.atan2(math.sin(heading), math.cos(heading)))), 1
        )
        # The arrival: where the map puts the robot, the truth, and the odometry's drift so far.
        track_map.append(np.array(g.pose_in('map')[:2]))
        track_truth.append(g.truth_xy())
        entry['sample'] = len(track_map) - 1
        entry['odom_error_m'] = g.error_in('odom', truth_in_odom)
        entry['travelled_m'] = round(travelled_m, 1)
        report['goals'].append(entry)
        print(json.dumps(entry))
    # The truth in map coordinates, by the rigid fit of the whole track: the map's own heading
    # and origin against the world are free, its consistency is what navigation needs.
    rotation, offset = fit_se2(np.array(track_map), np.array(track_truth))
    truth_map = np.array(track_truth) @ rotation.T + offset
    residual = np.linalg.norm(np.array(track_map) - truth_map, axis=1)
    for entry in report['goals']:
        if 'sample' in entry:
            entry['truth_to_goal_m'] = round(
                float(np.linalg.norm(truth_map[entry['sample']] - np.array(entry['goal_map']))), 3
            )
            entry['map_pose_error_m'] = round(float(residual[entry['sample']]), 3)
            print(json.dumps(entry))
    report['map_rotation_rad'] = round(math.atan2(rotation[1, 0], rotation[0, 0]), 4)
    report['map_error_rmse_m'] = round(float(np.sqrt(np.mean(residual**2))), 3)
    report['map_error_max_m'] = round(float(residual.max()), 3)
    reached = sum(
        1
        for e in report['goals']
        if e.get('truth_to_goal_m', 1e9) <= REACHED_M and not e.get('fell')
    )
    report['reached'] = reached
    # The odometry's drift per distance walked: reported, not gated (the map corrects it).
    report['odom_drift_pct'] = round(
        100.0 * g.error_in('odom', truth_in_odom) / max(travelled_m, 1.0), 2
    )
    report['pass'] = {
        'goals_reached': bool(goals) and reached / len(goals) >= MIN_SUCCESS,
        'start_found': not wrong_start
        or (
            report['start_error_m'] <= MAX_START_ERROR_M
            and math.radians(report['start_yaw_error_deg']) <= MAX_START_YAW_RAD
        ),
        'no_falls': not any(e.get('fell') for e in report['goals']),
        'map_pose_error': report['map_error_max_m'] <= MAX_MAP_ERROR_M,
    }
    yaw_errors = [e['yaw_error_deg'] for e in report['goals'] if 'yaw_error_deg' in e]
    report['yaw_error_max_deg'] = max(yaw_errors, default=None)
    print(
        json.dumps(
            {
                k: report.get(k)
                for k in (
                    'odom_rest_drift_m',
                    'odom_drift_pct',
                    'map_rotation_rad',
                    'map_error_rmse_m',
                    'map_error_max_m',
                    'reached',
                    'yaw_error_max_deg',
                    'start_error_m',
                    'start_yaw_error_deg',
                )
            }
        )
    )
    # A mapping run leaves its map for a localization run (mode:=localization map:=.../map.yaml).
    save = g.create_client(SaveMap, '/slam_toolbox/save_map')
    if save.wait_for_service(timeout_sec=2.0):
        request = SaveMap.Request()
        request.name.data = str((out / 'map').resolve())
        saved = save.call_async(request)
        g.spin_until(lambda: saved.done(), 60.0)
        report['map_saved'] = bool(saved.done() and saved.result().result == 0)
    (out / 'nav.json').write_text(json.dumps(report, indent=1))
    trace.write(out / 'trace.csv')
    print(json.dumps(report['pass']))
    g.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all(report['pass'].values()) else 1)


if __name__ == '__main__':
    main()
