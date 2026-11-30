"""Explores a world from scratch with canopy and SAM 3.1, then scores the semantic map's ladders
against the simulator's truth: which ladders it found, by placement, false ladders, position and
height error, and how long it took. Run in the stack container while the simulator, the stack
with the semantic map (sighthound_bringup semantic_map:=true) and SAM 3.1 run
(tests/sim/run.sh <world> <seconds> semantic_gate):

    python3 tests/sim/semantic_gate.py data/sim/runs/<name>

The exploration is canopy's loop as its behaviour tree runs it: frontier viewpoints until the map
is closed, then coverage viewpoints until the cameras have seen it. At each viewpoint Nav2 walks
there, and per heading the B2 turns, then looks around with the postures of LOOK_AROUND, dwelling
at each for a keyframe. After the last one the detectors' queues drain, canopy cleans up and
saves. GATE_DRIVER=tree runs the same exploration as sighthound_orchestration's ExploreSite mission
instead, through sighthound_bt_executor. GATE_GO_TO=true then walks to every ladder found with the
GoToLadder skill and measures where the robot stopped and whether it faces the ladder.
GATE_INSPECT=true then runs the patrol on every ladder found, as a mission of LocalizeLadder and
InspectLadder (GATE_STATIONS stations at most) through sighthound_bt_executor, and scores each
ladder's stance after its local fit, the views saved and the tag labels read. Writes
semantic_gate.json; exits 1 when the gate fails: a standing or leaning ladder missed, a false
ladder, a ladder placed further off than MAX_POSITION_M, a ladder not reached, a stance wrong, or
an inspected ladder without views or with its tag label unread. Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from canopy_msgs.msg import WorldObject, WorldObjectArray
from canopy_msgs.srv import NextViewpoint, ReportViewpoint
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sighthound_msgs.msg import InspectionEvent, LadderArray
from sighthound_msgs.srv import LadderApproach
from std_msgs.msg import UInt32
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gatekit.geometry import yaw_of  # noqa: E402
from gatekit.ladders import category  # noqa: E402
from ladder_scan import Scan, turn_by  # noqa: E402
from nav_gate import Trace, turn_once  # noqa: E402

PROFILE = Path('ros_ws/src/sighthound_description/config/sensors.yaml')
#: The look-around at each heading, as SetPosture goals (the adapter's limits: pitch 0.3 rad,
#: height -0.10 to +0.05 m), in order; LOOK_AROUND names them, comma-separated. Nose down tilts
#: the top RealSense toward the floor near the robot, nose up toward ladder tops; the level view is
#: taken on arrival, and the B2 goes back to level before it walks on.
POSTURES = {
    'up': {'pitch_rad': -0.3, 'height_offset_m': 0.05},
    'down': {'pitch_rad': 0.3, 'height_offset_m': -0.10},
    'level': {'preset': 'neutral'},
}
LOOK_AROUND = [name for name in os.environ.get('LOOK_AROUND', 'up,down').split(',') if name]
#: After a posture settles, this long for canopy's keyframe: its settle_s (1.0 s) and a frame,
#: simulated seconds.
KEYFRAME_DWELL_S = 1.3
#: The whole exploration may take this long, simulated seconds (EXPLORE_S overrides it).
EXPLORE_S = float(os.environ.get('EXPLORE_S', '1500'))
#: Walking to a viewpoint may take this long, simulated seconds.
WALK_TIMEOUT_S = 120.0
#: A viewpoint this near counts as reached without walking, m: Nav2's progress check fails a goal
#: nearer than its 0.5 m movement radius (ExploreSite's arrived_within_m).
ARRIVED_M = 0.5
#: After exploring, the detectors' queues may take this long to drain, simulated seconds.
DRAIN_S = 300.0
#: A mapped ladder is one of the truth's when its centre lies this close to the true box, m.
MATCH_M = 1.0
#: The gate: a found ladder's centre within this of the true box's centre, m.
MAX_POSITION_M = 0.5
#: The script driver's passes, in order (GATE_PASSES, comma-separated): coverage alone makes a
#: short test of the camera pass and its second looks.
PASSES = [p for p in os.environ.get('GATE_PASSES', 'frontier,coverage').split(',') if p]
#: script: this file's loop explores; tree: sighthound_orchestration's ExploreSite mission does.
DRIVER = os.environ.get('GATE_DRIVER', 'script')
#: Walk to each ladder found with GoToLadder, then check the stop.
GO_TO = os.environ.get('GATE_GO_TO', 'false') == 'true'
#: After exploring, fit and inspect every ladder found (LocalizeLadder, then InspectLadder).
INSPECT = os.environ.get('GATE_INSPECT', 'false') == 'true'
#: InspectLadder's stations_max: 0 for all a ladder's stance needs, 3 for the short form.
STATIONS_MAX = int(os.environ.get('GATE_STATIONS', '3'))
#: The patrol's mission for one ladder: its fit, then its inspection (which runs even when the
#: fit's walk fails, as an agent would send it). stations_max is written as a decimal, as NervROS
#: writes numbers: "3" would make the subtree's entry an int against NextStation's double.
PATROL_MISSION = """<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <ForceSuccess name="inspect_even_unfitted">
        <SubTree ID="LocalizeLadder" name="s1_LocalizeLadder" ladder="{ladder}"
                 stance="{{s1_stance}}" converged="{{s1_converged}}"/>
      </ForceSuccess>
      <SubTree ID="InspectLadder" name="s2_InspectLadder" ladder="{ladder}" mode="full"
               stations_max="{stations}" views="{{s2_views}}" label_found="{{s2_label_found}}"/>
    </Sequence>
  </BehaviorTree>
</root>
"""
#: The longest the patrol of one ladder may take, wall seconds (the two macros' limits).
PATROL_WALL_S = 1500.0
#: GoToLadder reached a ladder when the robot faces its centre within this, rad,
MAX_FACING_RAD = math.radians(15.0)
#: and stands this close to the approach pose, m: Nav2's goal tolerance and the turn's drift.
MAX_STOP_M = 0.5


class Gate(Scan):
    """Scan's robot, truth and actions, with canopy's services, objects and the queues."""

    def __init__(self) -> None:
        super().__init__()
        self.next_viewpoint = self.create_client(NextViewpoint, '/canopy/next_viewpoint')
        self.report_viewpoint = self.create_client(ReportViewpoint, '/canopy/report_viewpoint')
        self.clean_up = self.create_client(Trigger, '/canopy/clean_up')
        self.save = self.create_client(Trigger, '/canopy/save')
        self.approach = self.create_client(LadderApproach, '/ladders/approach')
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.objects: list[WorldObject] = []
        self.create_subscription(
            WorldObjectArray,
            '/canopy/objects',
            lambda m: setattr(self, 'objects', list(m.objects)),
            latched,
        )
        #: canopy object id -> ladder id on /ladders.
        self.ladder_ids: dict[str, str] = {}
        #: Each /ladders entry's stance by canopy object id (sighthound_msgs/Ladder STANCE_*).
        self.stances: dict[str, int] = {}
        self.create_subscription(
            LadderArray,
            '/ladders',
            lambda m: setattr(self, 'ladder_ids', {lad.object_id: lad.id for lad in m.ladders})
            or setattr(self, 'stances', {lad.object_id: lad.stance for lad in m.ladders}),
            latched,
        )
        cameras = yaml.safe_load(PROFILE.read_text())['sensors']['cameras']
        #: Every InspectionEvent seen.
        self.events: list[InspectionEvent] = []
        self.create_subscription(
            InspectionEvent,
            '/inspection/events',
            self.events.append,
            QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE),
        )
        #: Frames waiting at each detector, by camera.
        self.queues: dict[str, int] = {}
        # Every camera: lidar depth gives a colour camera a detector. One without never reports,
        # so it does not hold up the wait.
        for camera in (c['name'] for c in cameras):
            self.create_subscription(
                UInt32,
                f'/detector_{camera}/queue',
                lambda m, c=camera: self.queues.__setitem__(c, m.data),
                latched,
            )

    def call(self, client, request, wall_limit_s: float = 30.0):
        """Return a service's answer, or None when it does not answer in time."""
        if not client.wait_for_service(timeout_sec=wall_limit_s):
            return None
        future = client.call_async(request)
        self.spin_until(future.done, wall_limit_s)
        return future.result() if future.done() else None

    def map_yaw(self) -> float:
        t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        return yaw_of(t.transform.rotation)

    def walk_map(self, pose: PoseStamped) -> bool:
        """Walk to a map pose with Nav2; return whether it got there."""
        # As ExploreSite: a goal this near is reached, and the turns give its headings.
        at = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        if (
            math.hypot(
                pose.pose.position.x - at.translation.x, pose.pose.position.y - at.translation.y
            )
            <= ARRIVED_M
        ):
            return True
        # As ExploreSite: the walk ends at the position, and the turns give the headings.
        tree = str(
            Path(get_package_share_directory('sighthound_navigation'))
            / 'config'
            / 'navigate_to_position.xml'
        )
        sent = self.nav.send_goal_async(NavigateToPose.Goal(pose=pose, behavior_tree=tree))
        self.spin_until(sent.done, 30.0)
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

    def look_around(self, heading_rad: float) -> int:
        """Face a map heading, then hold each posture for a keyframe; return postures held."""
        turn = math.remainder(heading_rad - self.map_yaw(), 2.0 * math.pi)
        if abs(turn) > math.radians(3.0):
            turn_by(self, turn)
            self.wait_still()
        held = 0
        for name in LOOK_AROUND:
            if self.set_posture(POSTURES[name]):
                held += 1
                self.wait_sim(KEYFRAME_DWELL_S)
        if LOOK_AROUND and LOOK_AROUND[-1] != 'level':
            self.set_posture(POSTURES['level'])  # the adapter walks only from level
        return held

    def world_xy(self, x: float, y: float) -> np.ndarray:
        """Return a map point in the world (the inverse of Scan.walk's world-to-map)."""
        rotation, map0, world0 = self.map_from_world
        c, s = math.cos(-rotation), math.sin(-rotation)
        d = np.array([x, y]) - map0
        return world0 + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])


def explore(g: Gate) -> dict:
    """Run canopy's two passes until both are done or EXPLORE_S runs out; return the counts."""
    counts = {'viewpoints': 0, 'reached': 0, 'stuck': 0, 'postures': 0, 'passes_done': []}
    started = g.sim_s
    for mode in PASSES:
        while g.sim_s - started < EXPLORE_S:
            answer = g.call(g.next_viewpoint, NextViewpoint.Request(mode=mode), 120.0)
            if answer is None:
                counts['error'] = f'canopy did not answer next_viewpoint ({mode})'
                return counts
            if answer.status == NextViewpoint.Response.STATUS_DONE:
                counts['passes_done'].append(mode)
                break
            if answer.status == NextViewpoint.Response.STATUS_UNAVAILABLE:
                g.wait_sim(2.0)
                continue
            if answer.status == NextViewpoint.Response.STATUS_STUCK:
                # Its last viewpoints were unreached from here: half a turn shows it more.
                counts['stuck'] += 1
                turn_by(g, math.pi)
                continue
            counts['viewpoints'] += 1
            reached = g.walk_map(answer.pose)
            if reached:
                counts['reached'] += 1
                for heading in answer.headings:
                    counts['postures'] += g.look_around(float(heading))
            g.call(
                g.report_viewpoint,
                ReportViewpoint.Request(viewpoint_id=answer.viewpoint_id, reached=reached),
            )
            print(
                f'{mode} viewpoint {answer.viewpoint_id}: '
                f'{"reached" if reached else "unreached"}, {len(answer.headings)} headings, '
                f'{g.sim_s - started:.0f} s, queues {g.queues}',
                flush=True,
            )
    counts['explore_s'] = round(g.sim_s - started, 1)
    return counts


def run_tree(g: Gate, tree: str, wall_limit_s: float) -> int:
    """Run a tree with sighthound_bt_executor (a path, or one relative to its trees directory);
    return its exit code, -1 when it overran."""
    # ros2 run, not ros2 launch: a launch exits 0 whatever its nodes do.
    share = Path(get_package_share_directory('sighthound_orchestration'))
    command = [
        'ros2',
        'run',
        'sighthound_orchestration',
        'sighthound_bt_executor',
        '--ros-args',
        '--params-file',
        str(share / 'config' / 'sighthound_bt_executor.yaml'),
        '-p',
        f'tree_file:={share / "trees" / tree}',
        '-p',
        f'library_dir:={share / "trees" / "library"}',
        '-p',
        'use_sim_time:=true',
    ]
    with subprocess.Popen(command, stdout=sys.stdout, stderr=subprocess.STDOUT) as process:
        started = time.monotonic()
        while process.poll() is None:
            rclpy.spin_once(g, timeout_sec=0.2)
            if time.monotonic() - started > wall_limit_s:
                process.terminate()
                process.wait(30)
                return -1
        return process.returncode


def go_to_ladders(g: Gate, ladders: list[dict], out: Path) -> list[dict]:
    """Walk to each found ladder with GoToLadder and measure the stop against the truth."""
    by_id = {lad['id']: lad for lad in g.ladders}
    visits = []
    for entry in ladders:
        ladder_id = g.ladder_ids.get(entry.get('canopy_id', ''))
        if ladder_id is None:
            continue
        # The pose GoToLadder asks for too, in the world.
        answer = g.call(g.approach, LadderApproach.Request(id=ladder_id, standoff=0.0))
        goal = (
            g.world_xy(answer.pose.pose.position.x, answer.pose.pose.position.y)
            if answer is not None and answer.success
            else None
        )
        mission = out / f'go_to_{ladder_id}.xml'
        mission.write_text(
            '<root BTCPP_format="4" main_tree_to_execute="Mission">\n'
            '  <BehaviorTree ID="Mission">\n'
            f'    <SubTree ID="GoToLadder" ladder="{ladder_id}" standoff="0.0"/>\n'
            '  </BehaviorTree>\n</root>\n'
        )
        code = run_tree(g, str(mission.resolve()), 600.0)
        g.wait_still()
        p, q = g.truth.pose.pose.position, g.truth.pose.pose.orientation
        low, high = (np.asarray(v) for v in by_id[entry['id']]['box_m'])
        centre = (low[:2] + high[:2]) / 2.0
        bearing = math.atan2(centre[1] - p.y, centre[0] - p.x)
        facing = abs(math.remainder(bearing - yaw_of(q), 2.0 * math.pi))
        visit = {
            'ladder': entry['id'],
            'id': ladder_id,
            'exit_code': code,
            'standing_off_m': round(box_gap(np.array([p.x, p.y]), by_id[entry['id']]['box_m']), 2),
            'facing_error_deg': round(math.degrees(facing), 1),
            'stop_error_m': None
            if goal is None
            else round(math.hypot(p.x - goal[0], p.y - goal[1]), 2),
        }
        visit['reached'] = (
            code == 0
            and facing <= MAX_FACING_RAD
            and visit['stop_error_m'] is not None
            and visit['stop_error_m'] <= MAX_STOP_M
        )
        print(f'GoToLadder {ladder_id} ({entry["id"]}): {visit}', flush=True)
        visits.append(visit)
    return visits


#: sighthound_msgs/Ladder's STANCE_* values.
STANCES = {0: 'unknown', 1: 'upright', 2: 'lying'}


def box_gap(xy: np.ndarray, box: list) -> float:
    """Return how far a point lies from a world box's footprint, 0 inside it, m."""
    low, high = np.asarray(box[0][:2]), np.asarray(box[1][:2])
    return float(np.linalg.norm(np.maximum(np.maximum(low - xy, xy - high), 0.0)))


def patrol(g: Gate, result: dict, out: Path) -> list[dict]:
    """Fit and inspect each found ladder with one mission per ladder; score its stance, views and
    tag label against the truth."""
    truth = {lad['id']: lad for lad in g.ladders}
    visits = []
    for entry in (x for x in result['ladders'] if x['found']):
        ladder_id = g.ladder_ids.get(entry['canopy_id'])
        if ladder_id is None:
            continue
        mission = out / f'patrol_{ladder_id}.xml'
        mission.write_text(PATROL_MISSION.format(ladder=ladder_id, stations=float(STATIONS_MAX)))
        seen = len(g.events)
        sim0 = g.sim_s
        code = run_tree(g, str(mission.resolve()), PATROL_WALL_S)
        g.spin_until(lambda: False, 2.0)  # the last events and the merged /ladders
        events = [e for e in g.events[seen:] if e.ladder_id == ladder_id]
        codes = [c for e in events for c in e.codes if c.readable]
        marker = truth[entry['id']].get('marker', 'none')
        stance = STANCES.get(g.stances.get(entry['canopy_id'], 0), 'unknown')
        visit = {
            'id': entry['id'],
            'ladder': ladder_id,
            'category': entry['category'],
            'tree_exit_code': code,
            'patrol_s': round(g.sim_s - sim0, 1),
            'stance_after': stance,
            'views': len(events),
            'frames': sum(len(e.evidence_ids) for e in events),
            'codes': sorted({(c.type, c.id, c.payload) for c in codes}),
            'marker': marker,
            'label': truth[entry['id']].get('label', 'valid'),
        }
        visit['label_read'] = any(c.type == marker for c in codes)
        visits.append(visit)
        print(
            f"patrol {entry['id']} ({ladder_id}): {stance}, {visit['views']} views, codes "
            f"{visit['codes']}, {visit['patrol_s']} s",
            flush=True,
        )
    return visits


def score(g: Gate) -> dict:
    """Match the ladders on /ladders (canopy's, less what ladder_index leaves out) to the truth's,
    nearest first."""
    mapped = []
    for o in g.objects:
        if o.label != 'ladder' or o.state == WorldObject.STATE_REMOVED or o.id not in g.ladder_ids:
            continue
        xy = g.world_xy(o.pose.position.x, o.pose.position.y)
        mapped.append(
            {
                'id': o.id,
                'xy': xy,
                'top_m': o.pose.position.z + o.size.z / 2.0,
                'size_m': [round(o.size.x, 2), round(o.size.y, 2), round(o.size.z, 2)],
                'observations': o.observations,
            }
        )
    pairs = sorted(
        (
            (box_gap(m['xy'], lad['box_m']), i, j)
            for i, m in enumerate(mapped)
            for j, lad in enumerate(g.ladders)
        ),
        key=lambda p: p[0],
    )
    taken_m, taken_l, matches = set(), set(), {}
    for gap, i, j in pairs:
        if gap > MATCH_M or i in taken_m or j in taken_l:
            continue
        taken_m.add(i)
        taken_l.add(j)
        matches[j] = i
    ladders = []
    for j, lad in enumerate(g.ladders):
        low, high = np.asarray(lad['box_m'][0]), np.asarray(lad['box_m'][1])
        entry = {
            'id': lad['id'],
            'type': lad['type'],
            'placement': lad['placement'],
            'category': category(lad),
            'found': j in matches,
        }
        if j in matches:
            m = mapped[matches[j]]
            entry.update(
                {
                    'canopy_id': m['id'],
                    'observations': m['observations'],
                    'position_error_m': round(
                        float(np.linalg.norm(m['xy'] - (low[:2] + high[:2]) / 2.0)), 2
                    ),
                    'height_error_m': round(float(m['top_m'] - high[2]), 2),
                    'size_m': m['size_m'],
                    'stance': STANCES.get(g.stances.get(m['id'], 0), 'unknown'),
                }
            )
        ladders.append(entry)
    false = [
        {
            'canopy_id': m['id'],
            'world_xy': [round(float(v), 2) for v in m['xy']],
            'size_m': m['size_m'],
            'observations': m['observations'],
        }
        for i, m in enumerate(mapped)
        if i not in taken_m
    ]
    return {'ladders': ladders, 'false_ladders': false}


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    g = Gate()
    # The velocity chain and the truth's motion, for turns that swing and spins in place.
    trace = Trace(g)
    if not g.spin_until(
        lambda: g.ladders is not None and g.truth is not None and g.sim_s is not None, 120.0
    ):
        sys.exit('No /sim/ladders, ground truth or clock')
    turn_once(g)  # Nav2 active and SLAM's first scans in
    g.align_map()
    started = time.monotonic()
    if DRIVER == 'tree':
        # ExploreSite drains the queues, cleans up and saves itself.
        sim0 = g.sim_s
        counts = {'tree_exit_code': run_tree(g, 'missions/explore_site.xml', 4.0 * EXPLORE_S)}
        counts['explore_s'] = round(g.sim_s - sim0, 1)
        drained = g.spin_until(lambda: g.queues and all(v == 0 for v in g.queues.values()), 5.0)
        cleaned = saved = None
    else:
        counts = explore(g)
        g.set_posture(POSTURES['level'])
        drained = g.spin_until(
            lambda: g.queues and all(v == 0 for v in g.queues.values()), DRAIN_S * 2.0
        )
        g.wait_sim(2.0)  # the last masks integrated
        cleaned = g.call(g.clean_up, Trigger.Request())
        saved = g.call(g.save, Trigger.Request())
    g.spin_until(lambda: False, 2.0)  # the objects after clean-up
    result = score(g)
    if GO_TO:
        result['go_to'] = go_to_ladders(g, [x for x in result['ladders'] if x['found']], out)
    if INSPECT:
        result['patrol'] = patrol(g, result, out)
    found = {
        c: [x['found'] for x in result['ladders'] if x['category'] == c]
        for c in ('standing', 'leaning', 'lying', 'folded')
    }
    placed = [x['position_error_m'] for x in result['ladders'] if x['found']]
    checks = {
        'standing_and_leaning_found': all(found['standing'] + found['leaning']),
        'no_false_ladder': not result['false_ladders'],
        f'positions_within_{MAX_POSITION_M}_m': all(e <= MAX_POSITION_M for e in placed),
        'queues_drained': bool(drained),
        # Fallen or upright: never the wrong one (unknown is safe: the patrol visits it).
        'no_wrong_stance': all(
            x['stance'] == 'unknown' or (x['stance'] == 'lying') == (x['category'] == 'lying')
            for x in result['ladders']
            if x['found']
        ),
    }
    if GO_TO:
        checks['every_found_ladder_reached'] = all(v['reached'] for v in result['go_to'])
    if INSPECT:
        visits = result['patrol']
        checks['no_wrong_stance_after_the_fit'] = all(
            v['stance_after'] == 'unknown'
            or (v['stance_after'] == 'lying') == (v['category'] == 'lying')
            for v in visits
        )
        checks['every_found_ladder_has_views'] = all(v['views'] > 0 for v in visits)
        checks['every_tag_label_read'] = all(
            v['label_read']
            for v in visits
            if v['marker'] in ('apriltag', 'aruco') and v['label'] != 'missing'
        )
    report = {
        'world': os.environ.get('WORLD', ''),
        'driver': DRIVER,
        'look_around': LOOK_AROUND,
        **counts,
        'wall_s': round(time.monotonic() - started, 1),
        'found': {c: f'{sum(v)}/{len(v)}' for c, v in found.items()},
        'cleaned': bool(cleaned and cleaned.success),
        'saved': saved.message if saved else None,
        **result,
        'checks': checks,
        'pass': all(checks.values()),
    }
    (out / 'semantic_gate.json').write_text(json.dumps(report, indent=1))
    trace.write(out / 'trace.csv')
    # The tree driver counts no viewpoints of its own.
    print(
        json.dumps(
            {k: report.get(k) for k in ('found', 'checks', 'pass', 'viewpoints', 'explore_s')}
        ),
        flush=True,
    )
    sys.exit(0 if report['pass'] else 1)


if __name__ == '__main__':
    main()
