"""Fits every ladder of a world from close by with ladder_localizer's ObserveLadder and scores the
fits against the simulator's truth after each station. Run in the stack container while the
simulator, the stack without canopy's world model and SAM 3.1 run
(tests/sim/run.sh <world> <seconds> localize_gate):

    python3 tests/sim/localize_gate.py data/sim/runs/<name>

The priors stand in for canopy's: this script publishes /canopy/objects itself, each ladder's true
centre moved by PRIOR_SIGMA_M and its box along the map's axes round the true footprint plus
PRIOR_PAD_M, as canopy's wall-aligned boxes are. The robot is placed (teleported) at up to
STATIONS stations round each ladder, 90 deg apart where the simulator lets it stand, at the
standoff that puts the top in the look-up posture's view, and takes two views at each, level (the
RealSense sees the feet and a ladder on the floor) and nose up (the level camera sees the top), as
LocalizeLadder does. After each lying ladder it checks /ladders/keepout covers it (then, since
SLAM's map moves a little as the robot is placed round the site).

Writes localize_gate.json; exits 1 when the gate fails: a stance wrong, a fit from two views or
more further than MAX_CENTRE_M off, a converged fit outside the bars, or a lying ladder's floor
not kept out. Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from canopy_msgs.msg import WorldObject, WorldObjectArray
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from sighthound_msgs.action import ObserveLadder
from sighthound_msgs.msg import Ladder, LadderArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gatekit.geometry import yaw_of  # noqa: E402
from gatekit.ladders import category  # noqa: E402
from gatekit.report import finish  # noqa: E402
from ladder_scan import Scan  # noqa: E402

#: Stations per ladder, at most.
STATIONS = 4
#: canopy's centre error: the priors' centres move this far (standard deviation per axis), m.
PRIOR_SIGMA_M = 0.2
#: canopy's boxes are wall-aligned and larger than the ladder: added round the true footprint, m.
PRIOR_PAD_M = 0.15
#: The front colour camera: its height standing and how far ahead of the trunk's centre, m; its
#: highest ray in the look-up posture above level, rad (ladder_index.yaml).
CAMERA_HEIGHT_M = 0.54
CAMERA_AHEAD_M = 0.39
REACH_RAD = 0.62
#: The camera's gap to the footprint's edge: at least this, m (feet and rungs fill the frame),
MIN_GAP_M = 1.0
#: and at most this, m (the RealSense's points end at 3 m).
MAX_GAP_M = 2.5
#: The gate: every fit from two views or more within this of the true centre, m (navigation
#: goals stay clear of the ladder),
MAX_CENTRE_M = 0.5
#: and a converged fit inside the bars: centre (m), heading of an elongated footprint (deg),
#: each side (m). Height is reported, not gated: the top is cut from close by (lower bound).
BAR_CENTRE_M = 0.20
BAR_YAW_DEG = 10.0
BAR_SIDE_M = 0.30
#: A lying ladder's footprint counts as kept out where a keepout point lies this close, m,
KEEPOUT_NEAR_M = 0.15
#: over at least this share of it.
KEEPOUT_COVER = 0.9
STANCES = {
    Ladder.STANCE_UNKNOWN: 'unknown',
    Ladder.STANCE_UPRIGHT: 'upright',
    Ladder.STANCE_LYING: 'lying',
}


class Localize(Scan):
    """Scan's robot, truth and postures, with the priors, ObserveLadder, /ladders and the
    keepout."""

    def __init__(self) -> None:
        super().__init__()
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.objects = self.create_publisher(WorldObjectArray, '/canopy/objects', latched)
        self.observe = ActionClient(self, ObserveLadder, '/ladders/observe')
        #: /ladders by canopy object id.
        self.index: dict[str, Ladder] = {}
        self.create_subscription(
            LadderArray,
            '/ladders',
            lambda m: setattr(self, 'index', {lad.object_id: lad for lad in m.ladders}),
            latched,
        )
        #: The newest keepout points, map frame, (n, 3).
        self.keepout = np.zeros((0, 3))
        self.create_subscription(
            PointCloud2,
            '/ladders/keepout',
            lambda m: setattr(
                self, 'keepout', point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'))
            ),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )

    def to_map(self, xy: np.ndarray) -> np.ndarray:
        """Return world points (n, 2) in the live map."""
        rotation, map0, world0 = self.map_from_world
        c, s = math.cos(rotation), math.sin(rotation)
        d = np.atleast_2d(xy) - world0
        return map0 + d @ np.array([[c, s], [-s, c]])

    def to_world(self, xy: np.ndarray) -> np.ndarray:
        """Return map points (n, 2) in the world."""
        rotation, map0, world0 = self.map_from_world
        c, s = math.cos(-rotation), math.sin(-rotation)
        d = np.atleast_2d(xy) - map0
        return world0 + d @ np.array([[c, s], [-s, c]])

    def observe_ladder(self, ladder_id: str, reset: bool) -> ObserveLadder.Result | None:
        """Take one view of a ladder; return the action's result, or None when it gave none."""
        if not self.observe.wait_for_server(timeout_sec=30.0):
            return None
        sent = self.observe.send_goal_async(ObserveLadder.Goal(id=ladder_id, reset=reset))
        self.spin_until(sent.done, 30.0)
        if not sent.done() or not sent.result().accepted:
            return None
        result = sent.result().get_result_async()
        self.spin_until(result.done, 60.0)
        return result.result().result if result.done() else None


def rectangle(fp: dict, pad_m: float = 0.0, spacing_m: float | None = None) -> np.ndarray:
    """Return a footprint's corners (4, 2), or a grid over it at a spacing, world frame."""
    c, s = math.cos(math.radians(fp['yaw_deg'])), math.sin(math.radians(fp['yaw_deg']))
    half_l, half_w = fp['length_m'] / 2.0 + pad_m, fp['width_m'] / 2.0 + pad_m
    if spacing_m is None:
        a, b = (
            np.array([-half_l, half_l, half_l, -half_l]),
            np.array([-half_w, -half_w, half_w, half_w]),
        )
    else:
        a, b = np.meshgrid(
            np.arange(-half_l, half_l + 1e-6, spacing_m),
            np.arange(-half_w, half_w + 1e-6, spacing_m),
        )
        a, b = a.ravel(), b.ravel()
    return np.asarray(fp['xy']) + np.stack([a * c - b * s, a * s + b * c], axis=1)


def priors(g: Localize, truth: list[dict], rng: np.random.Generator) -> WorldObjectArray:
    """Return canopy-like objects for the true ladders: centre moved, box along the map's axes."""
    out = WorldObjectArray()
    out.header.frame_id = 'map'
    out.header.stamp = g.get_clock().now().to_msg()
    for n, lad in enumerate(truth, start=1):
        corners = g.to_map(rectangle(lad['footprint'], PRIOR_PAD_M))
        low, high = corners.min(axis=0), corners.max(axis=0)
        centre = (low + high) / 2.0 + rng.normal(0.0, PRIOR_SIGMA_M, 2)
        z_low, z_high = lad['box_m'][0][2], lad['box_m'][1][2]
        o = WorldObject(
            id=f'O{n}',
            label='ladder',
            name=lad['id'],
            confidence=0.9,
            observations=5,
            state=WorldObject.STATE_ACTIVE,
        )
        o.pose.position.x, o.pose.position.y = float(centre[0]), float(centre[1])
        o.pose.position.z = (z_low + z_high) / 2.0
        o.pose.orientation.w = 1.0
        o.size.x, o.size.y, o.size.z = (
            float(high[0] - low[0]),
            float(high[1] - low[1]),
            z_high - z_low,
        )
        out.objects.append(o)
    return out


def stations(lad: dict) -> list[tuple[np.ndarray, float]]:
    """Return candidate robot poses round a ladder, world frame: four bearings 90 deg apart from
    its climbing side (or its short side), then the four between, each facing its centre."""
    fp = lad['footprint']
    height = lad['box_m'][1][2] - lad['box_m'][0][2]
    gap = float(np.clip((height - CAMERA_HEIGHT_M) / math.tan(REACH_RAD), MIN_GAP_M, MAX_GAP_M))
    first = lad.get('face_deg')
    first = fp['yaw_deg'] + 90.0 if first is None else first
    out = []
    for offset in (0, 90, 180, 270, 45, 135, 225, 315):
        bearing = math.radians(first + offset)
        relative = bearing - math.radians(fp['yaw_deg'])
        # The footprint's edge along the bearing, from its centre.
        edge = min(
            fp['length_m'] / 2.0 / max(abs(math.cos(relative)), 1e-6),
            fp['width_m'] / 2.0 / max(abs(math.sin(relative)), 1e-6),
        )
        reach = edge + gap + CAMERA_AHEAD_M
        xy = np.asarray(fp['xy']) + reach * np.array([math.cos(bearing), math.sin(bearing)])
        out.append((xy, bearing + math.pi))
    return out


def line_error_deg(a_deg: float, b_deg: float) -> float:
    """Return the angle between two headings of a line (modulo 180 deg), deg."""
    d = abs(a_deg - b_deg) % 180.0
    return min(d, 180.0 - d)


def score_fit(g: Localize, lad: dict, ladder: Ladder) -> dict:
    """Return how a ladder's fit (from an ObserveLadder result) compares with its truth."""
    fp = lad['footprint']
    height = lad['box_m'][1][2] - lad['box_m'][0][2]
    rotation = g.map_from_world[0]
    xy = g.to_world(np.array([ladder.pose.position.x, ladder.pose.position.y]))[0]
    yaw_deg = math.degrees(yaw_of(ladder.pose.orientation) - rotation)
    elongated = fp['length_m'] > 1.3 * fp['width_m']
    return {
        'pose_source': 'local' if ladder.pose_source == Ladder.POSE_LOCAL else 'map',
        'views': int(ladder.local_views),
        'converged': bool(ladder.converged),
        'flags': int(ladder.local_flags),
        'stance': STANCES.get(ladder.stance, 'unknown'),
        'centre_m': round(float(np.linalg.norm(xy - np.asarray(fp['xy']))), 3),
        'yaw_deg': round(line_error_deg(yaw_deg, fp['yaw_deg']), 1) if elongated else None,
        'length_m': round(ladder.size.x - fp['length_m'], 3),
        'width_m': round(ladder.size.y - fp['width_m'], 3),
        'height_m': round(ladder.size.z - height, 3),
        'height_lower_bound': bool(ladder.height_is_lower_bound),
    }


def failures(lad: dict, fit: dict) -> list[str]:
    """Return why a fit fails the gate (empty when it passes)."""
    why = []
    lying = category(lad) == 'lying'
    if fit['stance'] != 'unknown' and (fit['stance'] == 'lying') != lying:
        why.append(f"stance {fit['stance']}")
    if fit['pose_source'] != 'local':
        return why
    if fit['views'] >= 2 and fit['centre_m'] > MAX_CENTRE_M:
        why.append(f"centre {fit['centre_m']} m off")
    outside = (
        fit['centre_m'] > BAR_CENTRE_M
        or (fit['yaw_deg'] is not None and fit['yaw_deg'] > BAR_YAW_DEG)
        or abs(fit['length_m']) > BAR_SIDE_M
        or abs(fit['width_m']) > BAR_SIDE_M
    )
    if fit['converged'] and outside:
        why.append('converged outside the bars')
    return why


def keepout_cover(g: Localize, lad: dict) -> float:
    """Return the share of a ladder's footprint with a keepout point near it."""
    if len(g.keepout) == 0:
        return 0.0
    grid = g.to_map(rectangle(lad['footprint'], spacing_m=0.1))
    points = np.asarray(g.keepout)[:, :2]
    near = [np.min(np.hypot(*(points - p).T)) <= KEEPOUT_NEAR_M for p in grid]
    return float(np.mean(near))


def localize(g: Localize, lad: dict, ladder_id: str) -> list[dict]:
    """Take a view of a ladder at each station the simulator lets the robot stand on."""
    steps = []
    for xy, yaw in stations(lad):
        if len(steps) == STATIONS:
            break
        g.set_posture({'preset': 'neutral'})
        if not g.place(xy, yaw):
            continue
        g.wait_still()
        g.align_map()
        level = g.observe_ladder(ladder_id, reset=not steps)
        g.set_posture({'preset': 'look_up'})
        result = g.observe_ladder(ladder_id, reset=False)
        if level is None or not level.success:
            result = level
        if result is None or not result.success:
            steps.append(
                {
                    'station_xy': [round(float(v), 2) for v in xy],
                    'failed': True,
                    'message': result.message if result else 'no result',
                }
            )
            continue
        fit = score_fit(g, lad, result.ladder)
        fit.update(
            {
                'station_xy': [round(float(v), 2) for v in xy],
                'message': result.message,
                'failures': failures(lad, fit),
            }
        )
        steps.append(fit)
        print(f"{lad['id']} ({ladder_id}) station {len(steps)}: {result.message}", flush=True)
    g.set_posture({'preset': 'neutral'})
    return steps


def summarise(ladders: list[dict]) -> dict:
    """Return each station count's median and 90th percentile errors over the ladders."""
    out = {}
    for k in range(1, STATIONS + 1):
        fits = [
            s
            for lad in ladders
            for s in lad['steps'][k - 1 : k]
            if not s.get('failed') and s['pose_source'] == 'local'
        ]
        if not fits:
            continue
        row = {'fits': len(fits)}
        for key in ('centre_m', 'yaw_deg', 'length_m', 'width_m', 'height_m'):
            values = np.abs([f[key] for f in fits if f[key] is not None])
            if len(values):
                row[key] = [
                    round(float(np.median(values)), 3),
                    round(float(np.percentile(values, 90)), 3),
                ]
        row['converged'] = sum(f['converged'] for f in fits)
        out[str(k)] = row
    return out


def main() -> None:
    out = Path(sys.argv[1])
    rclpy.init()
    g = Localize()
    if not g.spin_until(
        lambda: g.ladders is not None and g.truth is not None and g.sim_s is not None, 300.0
    ):
        sys.exit('No /sim/ladders, ground truth or clock')
    if not g.spin_until(
        lambda: g.tf.can_transform('map', 'base_footprint', rclpy.time.Time()), 300.0
    ):
        sys.exit('No map -> base_footprint')
    g.align_map()
    truth = g.ladders
    g.objects.publish(priors(g, truth, np.random.default_rng(7)))
    if not g.spin_until(lambda: len(g.index) == len(truth), 60.0):
        sys.exit(f'/ladders lists {len(g.index)} of the {len(truth)} priors')
    ladders = []
    for n, lad in enumerate(truth, start=1):
        ladder_id = g.index[f'O{n}'].id
        entry = {
            'id': lad['id'],
            'ladder': ladder_id,
            'type': lad['type'],
            'placement': lad['placement'],
            'category': category(lad),
            'truth': {
                'footprint': lad['footprint'],
                'height_m': round(lad['box_m'][1][2] - lad['box_m'][0][2], 3),
            },
            'steps': localize(g, lad, ladder_id),
        }
        if entry['category'] == 'lying':
            g.wait_sim(3.0)  # a keepout period and more, with the fit merged
            g.align_map()
            entry['keepout_cover'] = round(keepout_cover(g, lad), 2)
        ladders.append(entry)
    failed = {}
    for entry in ladders:
        why = [
            f'station {k}: {w}'
            for k, step in enumerate(entry['steps'], start=1)
            for w in step.get('failures', [])
        ]
        if entry['category'] == 'lying':
            if entry['keepout_cover'] < KEEPOUT_COVER:
                why.append(f"keepout covers {entry['keepout_cover']:.0%} of it")
        if not any(not step.get('failed') for step in entry['steps']):
            why.append('no view taken')
        if why:
            failed[entry['id']] = why
    report = {
        'summary': summarise(ladders),
        'ladders': ladders,
        'failed': failed,
        'passed': not failed and bool(ladders),
    }
    (out / 'localize_gate.json').write_text(json.dumps(report, indent=2))
    for k, row in report['summary'].items():
        print(f'{k} station(s): {row}', flush=True)
    for name, why in failed.items():
        print(f'FAIL {name}: {"; ".join(why)}', flush=True)
    code = finish('localize_gate', len(ladders), failed)
    g.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
