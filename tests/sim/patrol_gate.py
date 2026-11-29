"""Patrols the ladders of a world as the robot does at the event, and scores at every capture
whether the robot faced the ladder. The ladders come from priors on the truth, as canopy would
give them (localize_gate's); each one gets a mission of LocalizeLadder and InspectLadder through
sighthound_bt_executor, so Nav2 walks to every station and the patrol's TurnTo turns the robot
there. Run in the stack container while the simulator, the stack without canopy's world model and
SAM 3.1 run (tests/sim/run.sh <world> <seconds> patrol_gate):

    python3 tests/sim/patrol_gate.py data/sim/runs/<name>

At each InspectionEvent it takes the robot's true pose and its map pose: the facing error is the
angle between the true heading and the bearing to the ladder's true centre (what the camera sees;
for a lying ladder its centre line, since each station along it faces the part in front of it),
the map facing error the same in the map against the fit (what the robot believes), and
the map error how far the map pose is from the truth. GATE_LADDERS (comma-separated world ids,
such as L1,L7) patrols those alone, in that order; GATE_STATIONS is InspectLadder's stations_max
(0 for all the stance needs). Writes patrol_gate.json with each ladder's captures and its image
index (frames, the bands some frame shows in full, sides, readable codes); exits 1 when a capture faced more than
MAX_FACING_DEG off its ladder or a ladder got no capture. Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sighthound_msgs.msg import InspectionEvent, Ladder

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gatekit.geometry import yaw_of  # noqa: E402
from gatekit.ladders import category  # noqa: E402
from gatekit.report import finish  # noqa: E402
from inspect_gate import Inspect  # noqa: E402
from localize_gate import priors  # noqa: E402
from nav_gate import turn_once  # noqa: E402
from semantic_gate import PATROL_MISSION, PATROL_WALL_S, box_gap, run_tree  # noqa: E402

#: A capture faces its ladder when the heading is within this of the bearing to its true centre,
#: deg: the front camera's 70 deg field (1280 px, fx 910) keeps a 0.5 m wide ladder whole at 2 m
#: up to about 28 deg off, but its sides and labels are seen squarely only near the axis.
MAX_FACING_DEG = 10.0
#: A band (bottom, middle, top) is seen when some frame has at least this much of it in view (the
#: image index's share of the band's projected box inside the image).
WHOLE_BAND = 0.9
LADDERS = [x for x in os.environ.get('GATE_LADDERS', '').split(',') if x]
STATIONS_MAX = int(os.environ.get('GATE_STATIONS', '0'))


class Patrol(Inspect):
    """Inspect's robot, priors and events, with the poses taken at each event."""

    def __init__(self) -> None:
        super().__init__()
        #: (event, true pose, map pose) per event, the poses as (x, y, yaw).
        self.captures: list[tuple[InspectionEvent, tuple, tuple | None]] = []
        self.create_subscription(
            InspectionEvent,
            '/inspection/events',
            self.on_event,
            QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE),
        )

    def on_event(self, event: InspectionEvent) -> None:
        # The robot stands still through a capture, so its pose now is the capture's.
        p, q = self.truth.pose.pose.position, self.truth.pose.pose.orientation
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            in_map = (
                t.transform.translation.x,
                t.transform.translation.y,
                yaw_of(t.transform.rotation),
            )
        except Exception:  # noqa: BLE001 - a TF gap leaves the map columns empty
            in_map = None
        self.captures.append((event, (p.x, p.y, yaw_of(q)), in_map))


def angle_deg(a_rad: float, b_rad: float) -> float:
    """Return the absolute difference of two angles, deg, in [0, 180]."""
    return abs(math.degrees(math.remainder(a_rad - b_rad, 2.0 * math.pi)))


def facing_deg(x: float, y: float, yaw: float, a: np.ndarray, b: np.ndarray) -> float:
    """Return how far the heading at (x, y) points past the floor segment a-b, deg: 0 when it
    points at the segment, which is a point when a equals b."""
    ta, tb = math.atan2(a[1] - y, a[0] - x), math.atan2(b[1] - y, b[0] - x)
    span = math.remainder(tb - ta, 2.0 * math.pi)
    if 0.0 <= math.remainder(yaw - ta, 2.0 * math.pi) * math.copysign(1.0, span) <= abs(span):
        return 0.0
    return round(min(angle_deg(ta, yaw), angle_deg(tb, yaw)), 1)


def centre_line(centre: np.ndarray, yaw: float, length_m: float) -> tuple:
    """Return the ends of a ladder's centre line on the floor, length_m long along yaw."""
    half = 0.5 * length_m * np.array([math.cos(yaw), math.sin(yaw)])
    return centre - half, centre + half


def score_capture(
    g: Patrol,
    lad: dict,
    fitted: Ladder | None,
    event: InspectionEvent,
    truth: tuple,
    in_map: tuple | None,
) -> dict:
    """Return one capture's facing, distance and map errors against the truth."""
    low, high = (np.asarray(v) for v in lad['box_m'])
    centre = (low[:2] + high[:2]) / 2.0
    extent = high[:2] - low[:2]
    lying = category(lad) == 'lying'
    # The world's lying ladders lie along x or y, so their box's long side is the centre line.
    line = (
        centre_line(centre, 0.0 if extent[0] >= extent[1] else math.pi / 2.0, extent.max())
        if lying
        else (centre, centre)
    )
    x, y, yaw = truth
    entry = {
        'station': event.station,
        'posture': event.posture,
        'purpose': event.purpose,
        'frames': len(event.evidence_ids),
        'facing_deg': facing_deg(x, y, yaw, *line),
        'distance_m': round(float(np.hypot(*(centre - (x, y)))), 2),
        'gap_m': round(box_gap(np.array([x, y]), lad['box_m']), 2),
    }
    if in_map is not None:
        mx, my, myaw = in_map
        rotation = g.map_from_world[0]
        expected = g.to_map(np.array([x, y]))[0]
        entry['map_error_m'] = round(float(np.hypot(expected[0] - mx, expected[1] - my)), 2)
        entry['map_yaw_error_deg'] = round(angle_deg(myaw, yaw + rotation), 1)
        if fitted is not None:
            c, size = fitted.pose.position, fitted.size
            fit = np.array([c.x, c.y])
            along = yaw_of(fitted.pose.orientation) + (0.0 if size.x >= size.y else math.pi / 2.0)
            fit_line = (
                centre_line(fit, along, max(size.x, size.y))
                if fitted.stance == Ladder.STANCE_LYING
                else (fit, fit)
            )
            entry['map_facing_deg'] = facing_deg(mx, my, myaw, *fit_line)
            fit_world = g.to_world(np.array([c.x, c.y]))[0]
            entry['fit_error_m'] = round(float(np.hypot(*(fit_world - centre))), 2)
    return entry


def index_summary(events: list[InspectionEvent], ladder_id: str) -> dict:
    """Return a ladder's image index in numbers: frames, and those showing the whole ladder."""
    folders = {e.evidence_dir for e in events if e.evidence_dir}
    for folder in folders:
        path = Path(folder) / ladder_id / 'index.json'
        if not path.is_file():
            continue
        index = json.loads(path.read_text())
        frames = index.get('frames', [])
        # Each band in full view in some frame: together the frames show the whole ladder.
        bands = sorted(
            {b for f in frames for b, share in f['bands'].items() if share >= WHOLE_BAND}
        )
        return {
            'frames': len(frames),
            'bands_seen': bands,
            'sides': sorted({f['side'] for f in frames}),
            'codes': sum(c.get('readable', False) for c in index.get('codes', [])),
        }
    return {'frames': 0, 'bands_seen': [], 'sides': [], 'codes': 0}


def patrol(g: Patrol, out: Path, lad: dict, n: int) -> dict:
    """Fit and inspect one ladder with the patrol's mission; score its captures."""
    fitted_entry = g.index.get(f'O{n}')
    ladder_id = fitted_entry.id
    mission = out / f'patrol_{ladder_id}.xml'
    mission.write_text(PATROL_MISSION.format(ladder=ladder_id, stations=float(STATIONS_MAX)))
    seen, sim0 = len(g.captures), g.sim_s
    code = run_tree(g, str(mission.resolve()), PATROL_WALL_S)
    g.spin_until(lambda: False, 2.0)  # the last events and the merged /ladders
    fitted = g.index.get(f'O{n}')
    captures = [
        c
        for c in g.captures[seen:]
        if c[0].ladder_id == ladder_id and c[0].kind == InspectionEvent.KIND_EVIDENCE
    ]
    scored = [score_capture(g, lad, fitted, *c) for c in captures]
    facing = [c['facing_deg'] for c in scored]
    entry = {
        'id': lad['id'],
        'ladder': ladder_id,
        'category': category(lad),
        'placement': lad['placement'],
        'tree_exit_code': code,
        'patrol_s': round(g.sim_s - sim0, 1),
        'stance': {Ladder.STANCE_UPRIGHT: 'upright', Ladder.STANCE_LYING: 'lying'}.get(
            fitted.stance if fitted else 0, 'unknown'
        ),
        'converged': bool(fitted.converged) if fitted else False,
        'stations': sorted({c['station'] for c in scored}),
        'captures': scored,
        'facing_max_deg': max(facing, default=None),
        'facing_median_deg': float(np.median(facing)) if facing else None,
        'index': index_summary([c[0] for c in captures], ladder_id),
    }
    print(
        f"{lad['id']} ({ladder_id}, {entry['category']}): exit {code}, "
        f"{len(entry['stations'])} stations, {len(scored)} captures, facing max "
        f"{entry['facing_max_deg']} median {entry['facing_median_deg']} deg, index "
        f"{entry['index']}, {entry['patrol_s']} s",
        flush=True,
    )
    return entry


def judge(ladders: list[dict]) -> dict:
    """Return the gate's failures by ladder."""
    failed = {}
    for entry in ladders:
        why = [
            f"station {c['station']} {c['posture']}: faced {c['facing_deg']} deg off"
            for c in entry['captures']
            if c['facing_deg'] > MAX_FACING_DEG
        ]
        if not entry['captures']:
            why.append('no capture')
        if why:
            failed[entry['id']] = why
    return failed


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    g = Patrol()
    if not g.spin_until(
        lambda: g.ladders is not None and g.truth is not None and g.sim_s is not None, 300.0
    ):
        sys.exit('No /sim/ladders, ground truth or clock')
    if not g.spin_until(
        lambda: g.tf.can_transform('map', 'base_footprint', rclpy.time.Time()), 300.0
    ):
        sys.exit('No map -> base_footprint')
    turn_once(g)  # Nav2 active and the localization's first scans in
    g.align_map()
    truth = g.ladders
    g.objects.publish(priors(g, truth, np.random.default_rng(7)))
    if not g.spin_until(lambda: len(g.index) == len(truth), 60.0):
        sys.exit(f'/ladders lists {len(g.index)} of the {len(truth)} priors')
    order = [
        (n, lad) for n, lad in enumerate(truth, start=1) if not LADDERS or lad['id'] in LADDERS
    ]
    if LADDERS:
        order.sort(key=lambda item: LADDERS.index(item[1]['id']))
    ladders = [patrol(g, out, lad, n) for n, lad in order]
    failed = judge(ladders)
    facing = [c['facing_deg'] for lad in ladders for c in lad['captures']]
    report = {
        'ladders': ladders,
        'failed': failed,
        'passed': not failed and bool(ladders),
        'captures': len(facing),
        'facing_max_deg': max(facing, default=None),
        'facing_over_deg': {str(t): sum(f > t for f in facing) for t in (5, 10, 20)},
    }
    (out / 'patrol_gate.json').write_text(json.dumps(report, indent=2))
    for name, why in failed.items():
        print(f'FAIL {name}: {"; ".join(why)}', flush=True)
    print(
        f"{report['captures']} captures, facing max {report['facing_max_deg']} deg, over "
        f"5/10/20 deg: {report['facing_over_deg']}",
        flush=True,
    )
    code = finish('patrol_gate', len(ladders), failed)
    g.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
