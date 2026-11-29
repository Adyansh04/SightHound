"""Inspects every ladder of a world (or the ids given after the output folder) as InspectLadder
does, with the robot placed (teleported) at
each station instead of walked, and scores the stations, the evidence and the label codes against
the simulator's truth. Run in the stack container while the simulator, the stack without canopy's
world model but with Nav2's costmaps, and SAM 3.1 run (tests/sim/run.sh <world> <seconds>
inspect_gate):

    python3 tests/sim/inspect_gate.py data/sim/runs/<name>

Per ladder: canopy-like priors (localize_gate's), two views at the first free station for the
local fit, then /ladders/viewpoints for the stations its stance needs; at each, every posture the
station lists, a CaptureEvidence and a refit. Writes inspect_gate.json; exits 1 when the gate
fails: a ladder with fewer stations than its stance needs and no reason, a capture without a frame
from every camera or a sidecar without the camera's pose, a code read as the wrong ladder (QR text
naming another id, or one tag id on two ladders), or a tag label never read. QR labels as built
are not expected to read (1.2 mm modules need 0.4 m); their decode rate is reported.
Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sighthound_msgs.action import CaptureEvidence
from sighthound_msgs.msg import InspectionEvent, Ladder
from sighthound_msgs.srv import LadderViewpoints

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gatekit.ladders import category  # noqa: E402
from gatekit.report import finish  # noqa: E402
from localize_gate import Localize, priors, stations  # noqa: E402

#: Cameras whose frames every capture saves (config/evidence_recorder.yaml).
CAMERAS = 2
#: Stations a stance needs (LadderViewpoints): lying ladders 2, the others 5.
NEEDED = {'lying': 2}
NEEDED_DEFAULT = 5
#: The gate wants at least this many of them free, else the ladder index must say why.
MIN_STATIONS = 2


class Inspect(Localize):
    """Localize's robot, priors and views, with the viewpoints, the captures and the events."""

    def __init__(self) -> None:
        super().__init__()
        self.viewpoints = self.create_client(LadderViewpoints, '/ladders/viewpoints')
        self.clear = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'
        )
        self.capture = ActionClient(self, CaptureEvidence, '/inspection/capture')
        #: Every InspectionEvent seen.
        self.events: list[InspectionEvent] = []
        self.create_subscription(
            InspectionEvent,
            '/inspection/events',
            self.events.append,
            QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE),
        )

    def ask_viewpoints(self, ladder_id: str) -> LadderViewpoints.Response | None:
        """Return the ladder index's stations for a ladder, or None when it does not answer.

        Clears the global costmap first, as InspectLadder does, so stale marks block nothing.
        """
        if self.clear.wait_for_service(timeout_sec=10.0):
            cleared = self.clear.call_async(ClearEntireCostmap.Request())
            self.spin_until(cleared.done, 10.0)
            self.wait_sim(3.0)  # the keepout (1 Hz) and the lidar mark again
        if not self.viewpoints.wait_for_service(timeout_sec=30.0):
            return None
        future = self.viewpoints.call_async(LadderViewpoints.Request(id=ladder_id))
        self.spin_until(future.done, 30.0)
        return future.result() if future.done() else None

    def capture_view(
        self, ladder_id: str, station: int, posture: str
    ) -> CaptureEvidence.Result | None:
        """Save the evidence of one view; return the action's result, or None without one."""
        if not self.capture.wait_for_server(timeout_sec=30.0):
            return None
        sent = self.capture.send_goal_async(
            CaptureEvidence.Goal(
                ladder_id=ladder_id, station=station, posture=posture, purpose='ring'
            )
        )
        self.spin_until(sent.done, 30.0)
        if not sent.done() or not sent.result().accepted:
            return None
        result = sent.result().get_result_async()
        self.spin_until(result.done, 60.0)
        return result.result().result if result.done() else None


def sidecar_ok(event: InspectionEvent, evidence_id: str) -> bool:
    """Return whether an evidence frame and its sidecar exist, the sidecar with a camera pose."""
    ladder, number = evidence_id.rsplit('-', 1)
    folder = Path(event.evidence_dir) / ladder
    sidecar = folder / f'{number}.json'
    if not (folder / f'{number}.jpg').is_file() or not sidecar.is_file():
        return False
    return json.loads(sidecar.read_text()).get('camera_pose_map') is not None


def inspect(g: Inspect, lad: dict, ladder_id: str) -> dict:
    """Fit, then capture at every station the ladder index gives; return what happened."""
    entry = {'stations': [], 'captures': [], 'codes': []}
    # Two views from the first free station for the fit, as LocalizeLadder takes them.
    for xy, yaw in stations(lad):
        g.set_posture({'preset': 'neutral'})
        if g.place(xy, yaw):
            g.wait_still()
            g.observe_ladder(ladder_id, reset=True)
            g.set_posture({'preset': 'look_up'})
            g.observe_ladder(ladder_id, reset=False)
            g.set_posture({'preset': 'neutral'})
            break
    g.wait_sim(3.0)  # Nav2's costmap takes the keepout and the fit in
    answer = g.ask_viewpoints(ladder_id)
    if answer is None:
        entry['viewpoints'] = 'no answer'
        return entry
    entry['viewpoints'] = answer.message
    entry['viewpoints_success'] = bool(answer.success)
    rotation = g.map_from_world[0]
    for k, station in enumerate(answer.stations):
        pose = station.pose.pose
        xy = g.to_world(np.array([pose.position.x, pose.position.y]))[0]
        yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w) - rotation
        g.set_posture({'preset': 'neutral'})
        placed = g.place(xy, yaw)
        entry['stations'].append(
            {
                'xy': [round(float(v), 2) for v in xy],
                'placed': placed,
                'postures': list(station.postures),
                'top_in_view': bool(station.top_in_view),
            }
        )
        if not placed:
            continue
        g.wait_still()
        for posture in station.postures:
            g.set_posture({'preset': posture})
            result = g.capture_view(ladder_id, k, posture)
            g.observe_ladder(ladder_id, reset=False)
            entry['captures'].append(
                {
                    'station': k,
                    'posture': posture,
                    'ok': bool(result and result.success),
                    'evidence_ids': list(result.evidence_ids) if result else [],
                    'message': result.message if result else 'no result',
                }
            )
            if result and result.code_found:
                code = result.code
                entry['codes'].append(
                    {
                        'type': code.type,
                        'id': code.id,
                        'payload': code.payload,
                        'px_per_cell': round(code.px_per_cell, 2),
                        'skew_deg': round(code.skew_deg, 1),
                        'position': [code.position.x, code.position.y, code.position.z]
                        if code.has_position
                        else None,
                    }
                )
    g.set_posture({'preset': 'neutral'})
    return entry


def judge(g: Inspect, truth: list[dict], ladders: list[dict]) -> dict:
    """Return the gate's failures by ladder."""
    failed = {}
    by_event = {eid: event for event in g.events for eid in event.evidence_ids}
    tag_owner: dict[tuple[str, int], str] = {}
    for lad, entry in zip(truth, ladders, strict=True):
        why = []
        needed = NEEDED.get(category(lad), NEEDED_DEFAULT)
        if len(entry['stations']) < min(needed, MIN_STATIONS) and not entry.get('viewpoints'):
            why.append(f"{len(entry['stations'])} stations and no reason")
        for capture in entry['captures']:
            ids = capture['evidence_ids']
            if not capture['ok'] or len(ids) < CAMERAS:
                why.append(f"station {capture['station']} {capture['posture']}: {len(ids)} frames")
            elif not all(i in by_event and sidecar_ok(by_event[i], i) for i in ids):
                why.append(
                    f"station {capture['station']} {capture['posture']}: a sidecar "
                    'without a pose'
                )
        for code in entry['codes']:
            if code['type'] == 'qr' and code['payload']:
                named = (
                    json.loads(code['payload']).get('id')
                    if code['payload'].startswith('{')
                    else None
                )
                if named != lad['id']:
                    why.append(f'QR read as {named}')
            elif code['type'] in ('apriltag', 'aruco'):
                owner = tag_owner.setdefault((code['type'], code['id']), lad['id'])
                if owner != lad['id']:
                    why.append(f"{code['type']} {code['id']} also on {owner}")
        marker = lad.get('marker', 'none')
        if (
            marker in ('apriltag', 'aruco')
            and lad.get('label') != 'missing'
            and not any(c['type'] == marker for c in entry['codes'])
        ):
            why.append(f'{marker} label never read')
        if why:
            failed[lad['id']] = why
    return failed


def main() -> None:
    out = Path(sys.argv[1])
    rclpy.init()
    g = Inspect()
    if not g.spin_until(
        lambda: g.ladders is not None and g.truth is not None and g.sim_s is not None, 300.0
    ):
        sys.exit('No /sim/ladders, ground truth or clock')
    if not g.spin_until(
        lambda: g.tf.can_transform('map', 'base_footprint', rclpy.time.Time()), 300.0
    ):
        sys.exit('No map -> base_footprint')
    g.align_map()
    # Ladder ids after the output folder (LADDERS in run.sh) limit the gate to those ladders.
    wanted = set(sys.argv[2:])
    truth = [lad for lad in g.ladders if not wanted or lad['id'] in wanted]
    g.objects.publish(priors(g, truth, np.random.default_rng(7)))
    if not g.spin_until(lambda: len(g.index) == len(truth), 60.0):
        sys.exit(f'/ladders lists {len(g.index)} of the {len(truth)} priors')
    ladders = []
    for n, lad in enumerate(truth, start=1):
        ladder_id = g.index[f'O{n}'].id
        entry = inspect(g, lad, ladder_id)
        entry.update(
            {
                'id': lad['id'],
                'ladder': ladder_id,
                'type': lad['type'],
                'truth_footprint': lad['footprint'],
                'placement': lad['placement'],
                'marker': lad.get('marker', 'none'),
                'label': lad.get('label', 'valid'),
                'stance': {Ladder.STANCE_UPRIGHT: 'upright', Ladder.STANCE_LYING: 'lying'}.get(
                    g.index[f'O{n}'].stance, 'unknown'
                ),
            }
        )
        ladders.append(entry)
        print(
            f"{lad['id']} ({ladder_id}): {entry.get('viewpoints')}; "
            f"{len(entry['captures'])} captures, codes "
            f"{[(c['type'], c['id'], c['payload']) for c in entry['codes']]}",
            flush=True,
        )
    failed = judge(g, truth, ladders)
    qr = [lad for lad in ladders if lad['marker'] == 'qr' and lad['label'] != 'missing']
    report = {
        'ladders': ladders,
        'failed': failed,
        'passed': not failed and bool(ladders),
        'qr_read': f"{sum(any(c['payload'] for c in lad['codes']) for lad in qr)}/{len(qr)}",
    }
    (out / 'inspect_gate.json').write_text(json.dumps(report, indent=2))
    for name, why in failed.items():
        print(f'FAIL {name}: {"; ".join(why)}', flush=True)
    print(f"QR labels read: {report['qr_read']}", flush=True)
    code = finish('inspect_gate', len(ladders), failed)
    g.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
