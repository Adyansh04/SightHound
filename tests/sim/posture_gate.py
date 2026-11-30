"""Posture gate: posture changes leave the costmaps, the scan and the pose clean, and the adapter
stops the robot when Nav2 dies. The standing B2 tilts, turns and lowers its body through the
adapter's SetPosture action (Unitree's Euler and BodyHeight calls); any obstacle that appears in
a costmap meanwhile must be gone once it stands level again. Then it walks to a goal, and a part
of the stack is killed on the way (GATE_FAULT: controller, the Nav2 controller; lidar, the lidar
front end; lio, FAST-LIO): the robot must stop. GATE_POSTURES=false skips the postures. Run in
the stack container while the simulator and the bringup run (tests/sim/run.sh <world> <seconds>
posture_gate):

    python3 tests/sim/posture_gate.py data/sim/runs/<name>

Writes posture.json; exits 1 on a failed check. Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sighthound_msgs.action import SetPosture

sys.path.insert(0, str(Path(__file__).resolve().parent))
from nav_gate import Gate, free_goals, turn_once  # noqa: E402

#: The postures, as SetPosture goals: a preset, or roll, pitch, yaw (rad) and a height offset (m).
#: The extremes are the adapter's limits (roll 0.2, pitch 0.3, yaw 0.3 rad; -0.10 to +0.05 m).
POSES = {
    'neutral': {'preset': 'neutral'},
    'look_down': {'preset': 'look_down'},
    'look_up': {'preset': 'look_up'},
    'roll_left': {'roll_rad': 0.2},
    'roll_right': {'roll_rad': -0.2},
    'yaw_left': {'yaw_rad': 0.3},
    'yaw_right': {'yaw_rad': -0.3},
    'crouch': {'height_offset_m': -0.10},
    'rise': {'height_offset_m': 0.05},
    'inspect_low': {'roll_rad': 0.15, 'pitch_rad': 0.3, 'height_offset_m': -0.10},
}
#: Each sequence runs from neutral and returns to it; look_up then look_down swings the pitch
#: 0.6 rad without stopping at neutral.
SEQUENCES = [
    ['look_down'],
    ['look_up'],
    ['roll_left'],
    ['roll_right'],
    ['yaw_left'],
    ['yaw_right'],
    ['crouch'],
    ['rise'],
    ['look_up', 'look_down'],
    ['inspect_low'],
]
#: Each posture is held this long, and neutral this long before the leftovers are counted, s.
HOLD_S = 3.0
CLEAR_S = 5.0
#: A lethal cell counts as new this far from every lethal cell of the baseline, m (two cells).
NEW_CELL_M = 0.1
#: A scan beam is a phantom when it returns this much nearer than the baseline, turned by the
#: trunk's true change of heading, did within EDGE_BEAMS beams of it, m: an obstacle's edge moves a
#: beam or two when the stance shifts a few cm (20 Nov: 5 to 13 such beams after the postures,
#: both costmaps clear). After a posture, up to MAX_LEFT_BEAMS of the 360 may still differ.
PHANTOM_M = 0.5
EDGE_BEAMS = 2
MAX_LEFT_BEAMS = 3
#: The map pose may differ from the truth's own motion by this much after a posture, m and rad.
MAX_POSE_SHIFT_M = 0.05
MAX_YAW_SHIFT_RAD = 0.03
#: The walk is cut once this fast, m/s: near the walking controller's desired_linear_vel (0.35 in
#: sighthound_navigation's nav2_params.yaml), so the stop is measured at full speed.
KILL_MPS = 0.3
#: What GATE_FAULT kills mid-walk, and how soon the robot must stand still after it, s: lidar, the
#: collision monitor's 1 s source timeout on top of the stop; lio, the odometry's 0.5 s source
#: timeout, then TF goes stale under the controller and the collision monitor. None, for the
#: controller: within the distance the collision monitor keeps clear ahead (monitor_horizon_s),
#: since the gait steps in place for up to 1.8 s after a 4 cm slide (22 Nov, five kills at
#: 0.21-0.36 m/s: 0.04-0.19 m).
FAULTS = {
    'controller': ('lib/nav2_controller/controller_server', None),
    'lidar': ('lib/sighthound_localization/lidar_front_end', 2.5),
    'lio': ('lib/fast_lio/fastlio_mapping', 2.5),
}
#: Standing still: the truth's speed below these, m/s and rad/s.
STOPPED_MPS = 0.05
STOPPED_RPS = 0.1
#: The truth is compared with TF at its own stamp, this long after it (TF from FAST-LIO arrives
#: a scan period late), s.
TRUTH_AGE_S = 0.3


def yaw_of(q) -> float:
    """Return a quaternion's heading, rad."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def body_z(q) -> np.ndarray:
    """Return the body's z axis in its parent frame from a quaternion (x, y, z, w attributes)."""
    return np.array(
        [2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)]
    )


def lethal_xy(grid: OccupancyGrid) -> np.ndarray:
    """Return the centres of a costmap's lethal cells, N x 2, in the grid's frame, m."""
    info = grid.info
    data = np.asarray(grid.data, dtype=np.int16).reshape(info.height, info.width)
    ys, xs = np.nonzero(data >= 100)
    return np.column_stack(
        [
            info.origin.position.x + (xs + 0.5) * info.resolution,
            info.origin.position.y + (ys + 0.5) * info.resolution,
        ]
    )


def new_cells(now: np.ndarray, base: np.ndarray) -> np.ndarray:
    """Return the cells of now that lie more than NEW_CELL_M from every cell of base."""
    if len(now) == 0 or len(base) == 0:
        return now
    keep = np.ones(len(now), dtype=bool)
    for start in range(0, len(now), 512):
        chunk = now[start : start + 512]
        d2 = ((chunk[:, None, :] - base[None, :, :]) ** 2).sum(axis=-1).min(axis=1)
        keep[start : start + 512] = d2 > NEW_CELL_M**2
    return now[keep]


class PostureGate(Gate):
    """The nav gate's node, plus both costmaps and the adapter's posture action."""

    def __init__(self) -> None:
        super().__init__()
        self.grids: dict[str, OccupancyGrid | None] = {'local': None, 'global': None}
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for name in self.grids:
            self.create_subscription(
                OccupancyGrid,
                f'/{name}_costmap/costmap',
                lambda m, n=name: self.grids.__setitem__(n, m),
                latched,
            )
        self.posture = ActionClient(self, SetPosture, '/adapter/set_posture')
        #: Recent truth messages, to compare with TF at matching stamps.
        self.truth_history: deque[Odometry] = deque(maxlen=100)
        self.create_subscription(
            Odometry, '/sim/ground_truth/odom', lambda m: self.truth_history.append(m), 10
        )

    def truth_at_age(self, age_s: float) -> Odometry | None:
        """Return the newest truth message at least age_s old, or None."""
        for msg in reversed(self.truth_history):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.sim_s - stamp >= age_s:
                return msg
        return None

    def frame_of(self, name: str) -> str:
        return 'odom' if name == 'local' else 'map'


class Watch:
    """New lethal cells, phantom beams and the pose against a baseline, sampled while it runs."""

    def __init__(self, g: PostureGate) -> None:
        self.g = g
        self.base: dict[str, np.ndarray] = {}
        self.base_ranges = np.zeros(0)
        #: The trunk's true heading when the baseline scan was taken, rad.
        self.base_yaw = 0.0
        self.start_here()

    def start_here(self) -> None:
        """Take the pose now as the start that pose_shift measures from."""
        self.start_map = self.g.pose_in('map')
        self.start_odom = self.g.pose_in('odom')
        self.start_truth = self.g.truth_xy()
        self.start_truth_yaw = self.g.truth_yaw()

    def baseline(self, seconds: float) -> None:
        """Take the union of lethal cells and the median scan over a while at neutral."""
        cells = {name: [] for name in self.g.grids}
        scans = []
        until = self.g.sim_s + seconds
        while self.g.sim_s < until:
            rclpy.spin_once(self.g, timeout_sec=0.05)
            for name, grid in self.g.grids.items():
                if grid is not None:
                    cells[name].append(lethal_xy(grid))
            if self.g.scan is not None:
                scans.append(np.asarray(self.g.scan.ranges, dtype=float))
        self.base = {
            name: np.unique(np.concatenate(c), axis=0) if c else np.zeros((0, 2))
            for name, c in cells.items()
        }
        self.base_ranges = np.median(np.array(scans), axis=0) if scans else np.zeros(0)
        self.base_yaw = yaw_of(self.g.truth.pose.pose.orientation)

    def sample(self) -> dict:
        """Return what differs from the baseline now: new cells per costmap, phantom beams."""
        out: dict = {}
        for name, grid in self.g.grids.items():
            fresh = new_cells(lethal_xy(grid), self.base[name]) if grid is not None else []
            here = self.g.pose_in(self.g.frame_of(name))
            out[name] = len(fresh)
            if len(fresh) and here is not None:
                out[f'{name}_nearest_m'] = float(
                    np.min(np.linalg.norm(np.asarray(fresh) - np.array(here[:2]), axis=1))
                )
                out[f'{name}_cells'] = np.asarray(fresh)
        # The trunk's tilt and height as TF has them (odom -> base_link, odom on the floor)
        # against the truth's at the same stamp (the flat world's floor at z 0): what decides
        # where the floor lands in the costmaps, about height error + range x tilt error.
        truth = self.g.truth_at_age(TRUTH_AGE_S)
        try:
            tf = self.g.tf.lookup_transform(
                'odom', 'base_link', rclpy.time.Time.from_msg(truth.header.stamp)
            ).transform
            cosine = float(np.dot(body_z(tf.rotation), body_z(truth.pose.pose.orientation)))
            out['tilt_error_deg'] = math.degrees(math.acos(min(1.0, cosine)))
            out['height_error_m'] = abs(tf.translation.z - truth.pose.pose.position.z)
        except Exception:  # noqa: BLE001 - no truth yet, or TF not there for that stamp
            pass
        ranges = np.asarray(self.g.scan.ranges, dtype=float) if self.g.scan else np.zeros(0)
        if len(ranges) == len(self.base_ranges):
            # The trunk truly turned by a little (the gait shuffles in a posture): the baseline
            # turned with it, or every obstacle edge would count as phantoms.
            turned = math.remainder(
                yaw_of(self.g.truth.pose.pose.orientation) - self.base_yaw, 2.0 * math.pi
            )
            base = np.roll(self.base_ranges, -round(turned / self.g.scan.angle_increment))
            seen = np.where(np.isfinite(base), base, np.inf)
            nearest = np.min([np.roll(seen, k) for k in range(-EDGE_BEAMS, EDGE_BEAMS + 1)], axis=0)
            phantom = np.isfinite(ranges) & (ranges < nearest - PHANTOM_M)
            out['phantom_beams'] = int(phantom.sum())
        return out

    def pose_shift(self) -> tuple[float, float, float, float]:
        """Return the pose's error against the truth's own motion since start_here.

        Returns:
            How far the map pose moved beyond the truth's motion, m; how far the map yaw and the
            odometry's yaw turned beyond the truth's own turn, rad; and that turn, rad: the gait
            may really turn the robot through a posture.
        """
        here, odom = self.g.pose_in('map'), self.g.pose_in('odom')
        moved_map = np.array(here[:2]) - np.array(self.start_map[:2])
        moved_truth = self.g.truth_xy() - self.start_truth
        turn = wrap(self.g.truth_yaw() - self.start_truth_yaw)
        map_rad = abs(wrap(here[2] - self.start_map[2] - turn))
        odom_rad = abs(wrap(odom[2] - self.start_odom[2] - turn))
        return float(np.linalg.norm(moved_map - moved_truth)), map_rad, odom_rad, turn


def wrap(angle_rad: float) -> float:
    """Return an angle wrapped to [-pi, pi], rad."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def monitor_horizon_s() -> float:
    """Return the collision monitor's look-ahead for the body, s.

    The body polygon's time_before_collision in sighthound_navigation's nav2_params.yaml: the
    monitor slows the robot so that nothing lies within this many seconds of travel ahead.
    """
    path = (
        Path(get_package_share_directory('sighthound_navigation')) / 'config' / 'nav2_params.yaml'
    )
    params = yaml.safe_load(path.read_text())['collision_monitor']['ros__parameters']
    return float(params['body']['time_before_collision'])


def stopped_in_limit(report: dict, max_stop_s: float | None) -> bool:
    """Whether the robot stood still within the fault's limit after the kill.

    Args:
        report: The gate's report, with the kill's speed_at_kill_mps, stop_s and stop_m.
        max_stop_s: The fault's time limit, s; None to hold the stop within the distance the
            collision monitor keeps clear at the kill's speed (written to the report as
            stop_limit_m).
    """
    if report.get('stop_s') is None:
        return False
    if max_stop_s is not None:
        return report['stop_s'] <= max_stop_s
    report['stop_limit_m'] = round(report['speed_at_kill_mps'] * monitor_horizon_s(), 2)
    return report['stop_m'] <= report['stop_limit_m']


def steady(entry: dict) -> bool:
    """Whether a posture left the map pose where the truth's own motion puts it."""
    return entry['pose_shift_m'] <= MAX_POSE_SHIFT_M and entry['yaw_shift_rad'] <= MAX_YAW_SHIFT_RAD


def yaw_posture(label: str) -> bool:
    """Whether a sequence turns the body in yaw.

    No skill holds one (the catalog's SetPosture offers neutral, look_up and look_down; the patrol
    the same), and the simulator's 2D SLAM turned the map 2.6 and 4.8 deg through yaw_left and
    yaw_right while the odometry stayed exact (22 Nov): their drift is reported, not gated.
    """
    return any('yaw_rad' in POSES[name] for name in label.split('+'))


def truth_speed(g: PostureGate) -> float:
    """Return the truth's speed over the ground, m/s."""
    v = g.truth.twist.twist.linear
    return math.hypot(v.x, v.y)


def still(g: PostureGate) -> bool:
    """Whether the truth says the robot neither walks nor turns."""
    twist = g.truth.twist.twist
    return (
        math.hypot(twist.linear.x, twist.linear.y) < STOPPED_MPS
        and abs(twist.angular.z) < STOPPED_RPS
    )


def pose_goal(name: str) -> SetPosture.Goal:
    goal = SetPosture.Goal()
    for key, value in POSES[name].items():
        setattr(goal, key, value)
    return goal


def fold(worst: dict, now: dict) -> None:
    """Keep the largest of each count in worst, with the cells and distance that came with it."""
    for key in ('local', 'global', 'phantom_beams', 'tilt_error_deg', 'height_error_m'):
        if now.get(key, 0) > worst.get(key, 0):
            worst[key] = now[key]
            for extra in (f'{key}_nearest_m', f'{key}_cells'):
                if extra in now:
                    worst[extra] = now[extra]


def hold(
    g: PostureGate, watch: Watch, name: str, seconds: float, worst: dict[str, dict]
) -> dict | None:
    """Send a posture and sample until it settled and held; the worst samples go to
    worst['moving'] (until the action finishes) and worst['held']."""
    sent = g.posture.send_goal_async(pose_goal(name))
    g.spin_until(lambda: sent.done(), 10.0)
    if not sent.done() or not sent.result().accepted:
        return None
    result = sent.result().get_result_async()
    until, give_up = None, g.sim_s + 30.0
    while (until is None and g.sim_s < give_up) or (until is not None and g.sim_s < until):
        rclpy.spin_once(g, timeout_sec=0.05)
        if until is None and result.done():
            until = g.sim_s + seconds
        fold(worst.setdefault('moving' if until is None else 'held', {}), watch.sample())
    if not result.done():
        return None
    return {
        'settled': bool(result.result().result.settled),
        'message': result.result().result.message,
    }


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/sim/runs/latest')
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    g = PostureGate()
    report: dict = {'postures': []}
    up = g.spin_until(
        lambda: g.map is not None
        and g.truth is not None
        and all(grid is not None for grid in g.grids.values())
        and g.pose_in('map') is not None
        and g.posture.wait_for_server(timeout_sec=0.1)
        and g.nav.wait_for_server(timeout_sec=0.1)
        and g.spin.wait_for_server(timeout_sec=0.1),
        600.0,
    )
    if not up:
        raise SystemExit(
            'No map, costmaps, truth, map -> base_footprint, adapter or Nav2 in 10 min'
        )
    # A full turn first: while mapping, slam_toolbox then has the room around the robot.
    report['spin'] = turn_once(g)
    # Standing at neutral: the costmaps and the scan as they should look afterwards.
    g.spin_until(lambda: False, 10.0)
    watch = Watch(g)
    watch.baseline(5.0)
    cells = {}
    for sequence in SEQUENCES if os.environ.get('GATE_POSTURES', 'true') == 'true' else []:
        label = '+'.join(sequence)
        # Each sequence's own shift: one posture's drift does not count against the next.
        watch.start_here()
        worst: dict[str, dict] = {}
        results = [hold(g, watch, name, HOLD_S, worst) for name in sequence]
        shift_posed = watch.pose_shift()
        back = hold(g, watch, 'neutral', CLEAR_S, worst)
        left = watch.sample()
        shift_m, yaw_rad, odom_yaw_rad, turn_rad = watch.pose_shift()
        entry = {
            'posture': label,
            'settled': all(r is not None and r['settled'] for r in results),
            'back_settled': back is not None and back['settled'],
        }
        # Moving: the ramps there and back; held: at the posture and back at neutral.
        for phase in ('moving', 'held'):
            w = worst.get(phase, {})
            entry[f'new_local_{phase}'] = w.get('local', 0)
            entry[f'new_global_{phase}'] = w.get('global', 0)
            entry[f'tilt_error_{phase}_deg'] = round(w.get('tilt_error_deg', 0.0), 2)
            entry[f'height_error_{phase}_m'] = round(w.get('height_error_m', 0.0), 3)
            for name in ('local', 'global'):
                if f'{name}_cells' in w:
                    cells[f'{label}_{name}_{phase}'] = w[f'{name}_cells']
                    entry[f'new_{name}_{phase}_nearest_m'] = round(w[f'{name}_nearest_m'], 2)
        # A yaw posture turns the scan with base_footprint: only its leftovers mean anything.
        entry['phantom_beams_max'] = max(
            worst.get(p, {}).get('phantom_beams', 0) for p in ('moving', 'held')
        )
        entry.update(
            {
                'left_local': left.get('local', 0),
                'left_global': left.get('global', 0),
                'left_phantom_beams': left.get('phantom_beams', 0),
                'pose_shift_posed_m': round(shift_posed[0], 3),
                'pose_shift_m': round(shift_m, 3),
                'yaw_shift_rad': round(yaw_rad, 4),
                'odom_yaw_shift_rad': round(odom_yaw_rad, 4),
                'truth_turn_rad': round(turn_rad, 4),
            }
        )
        report['postures'].append(entry)
        print(json.dumps(entry))
    if cells:
        np.savez_compressed(out / 'posture_new_cells.npz', **cells)

    # Then walk: nothing a posture left may block a goal, and killing a part of the stack
    # mid-way must stop the robot.
    fault = os.environ.get('GATE_FAULT', 'controller')
    pattern, max_stop_s = FAULTS[fault]
    report['fault'] = fault
    start = g.pose_in('map')
    goals = free_goals(g.map, np.array(start[:2]), 1, np.random.default_rng(3))
    report['walk'] = 'no goal'
    if goals:
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = (float(v) for v in goals[0])
        msg.pose.pose.orientation.w = 1.0
        sent = g.nav.send_goal_async(msg)
        g.spin_until(lambda: sent.done(), 30.0)
        speed = 0.0
        walked_from = g.sim_s
        while g.sim_s - walked_from < 60.0 and speed < 0.2:
            rclpy.spin_once(g, timeout_sec=0.05)
            v = g.truth.twist.twist.linear
            speed = math.hypot(v.x, v.y)
        report['walk'] = 'walking' if speed >= 0.2 else 'did not start'
        if speed >= 0.2:
            # The kill at full speed, where the stop is longest; at most 10 s into the walk.
            g.spin_until(lambda: truth_speed(g) >= KILL_MPS or g.sim_s - walked_from >= 10.0, 30.0)
            killed_at, killed_xy = g.sim_s, g.truth_xy()
            v = g.truth.twist.twist.linear
            report['speed_at_kill_mps'] = round(math.hypot(v.x, v.y), 2)
            subprocess.run(['pkill', '-KILL', '-f', pattern], check=False)
            stopped = g.spin_until(lambda: still(g) and g.sim_s - killed_at > 0.1, 30.0)
            report['stop_s'] = round(g.sim_s - killed_at, 2) if stopped else None
            # How far it went before it stood: what the collision monitor's stop must allow for.
            report['stop_m'] = (
                round(float(np.linalg.norm(g.truth_xy() - killed_xy)), 2) if stopped else None
            )
    posed = report['postures']
    report['pass'] = {
        'postures_settled': all(e['settled'] and e['back_settled'] for e in posed),
        'costmaps_clear_after': all(e['left_local'] == 0 and e['left_global'] == 0 for e in posed),
        'scan_clear_after': all(e['left_phantom_beams'] <= MAX_LEFT_BEAMS for e in posed),
        'pose_steady': all(steady(e) for e in posed if not yaw_posture(e['posture'])),
        'walked_after': report['walk'] == 'walking',
        'stopped_on_fault': stopped_in_limit(report, max_stop_s),
    }
    # Reported, not gated: see yaw_posture.
    report['yaw_pose_steady'] = all(steady(e) for e in posed if yaw_posture(e['posture']))
    (out / 'posture.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report['pass']))
    g.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all(report['pass'].values()) else 1)


if __name__ == '__main__':
    main()
