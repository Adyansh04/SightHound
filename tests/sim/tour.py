"""Takes the simulated B2 to each defective ladder of a world (sim-only /sim/teleport) and saves
its front camera's view from two distances in front of it, level, looking up and looking down,
and from beside its inspection label: reference images of the defects as the robot sees them. Run
like scenario.py, in the stack container while the
simulator runs:

    python3 tests/sim/tour.py data/sim/runs/<name>

Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose2D

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scenario import Scenario, save_ppm  # noqa: E402

CAMERA = '/camera/front_optical/color/image_raw'
#: Stand-off from the ladder (m) and the views taken there: (name, Euler pitch in rad, nose up < 0).
STOPS = (
    ('far', 2.8, (('level', 0.0), ('up', -0.3))),
    ('near', 1.5, (('level', 0.0), ('down', 0.3), ('up', -0.3))),
)
#: Where the label is seen from: in front of its face (m) and the views there.
LABEL_STOP = ('label', 1.5, (('level', 0.0), ('up', -0.3)))
#: Bearings tried around the ladder's climbing side (deg) until the simulator accepts a spot.
OFFSETS_DEG = (0, 25, -25, 50, -50, 75, -75)


def upright(s: Scenario) -> bool:
    """Return whether the B2 stands within 0.6 rad of upright (ground truth): the looks up and
    down pitch it 0.3 rad on purpose, a fall tilts it about 1 rad."""
    q = s.odom.pose.pose.orientation
    return 1.0 - 2.0 * (q.x * q.x + q.y * q.y) > math.cos(0.6)


def take_stop(
    s: Scenario, teleport, out: Path, name: str, target, facing_deg: float, distance_m: float, views
) -> list[str]:
    """Stand the B2 facing a point from a side (the bearing from the point towards the robot,
    deg) or near it, take the views there and save them as ``<name>_<view>``; another spot when a
    spot is blocked or the B2 tips over. Returns the frames saved, none if every spot failed."""
    centre = np.asarray(target[:2], dtype=float)
    for offset in OFFSETS_DEG:
        bearing = math.radians(facing_deg + offset)
        spot = centre + distance_m * np.array([math.cos(bearing), math.sin(bearing)])
        teleport.publish(Pose2D(x=float(spot[0]), y=float(spot[1]), theta=bearing + math.pi))
        s.spin_for(2.0)
        # The simulator refuses a spot where the B2 would stand in something (it stays put); on
        # broken ground it may land and tip over.
        if np.linalg.norm(s.pose()[0][:2] - spot) >= 0.3 or not upright(s):
            continue
        s.call(1002)
        s.spin_for(1.0)
        frames = {}
        for view, pitch in views:
            s.call(1051, {'x': 0.0, 'y': pitch, 'z': 0.0})
            s.spin_for(2.0)
            if not upright(s):
                print(f'{name}: the B2 tipped over; trying another spot')
                break
            if CAMERA in s.images:
                frames[f'{name}_{view}'] = s.images[CAMERA]
        else:
            s.call(1051, {'x': 0.0, 'y': 0.0, 'z': 0.0})
            s.spin_for(1.0)
            for frame, msg in frames.items():
                save_ppm(msg, out / frame)
            return list(frames)
    print(f'{name}: no spot {distance_m} m away worked')
    return []


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/sim/runs/latest')
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    s = Scenario(out)
    teleport = s.create_publisher(Pose2D, '/sim/teleport', 10)
    s.spin_for(3.0)
    if s.ladders is None:
        raise SystemExit('No /sim/ladders: is the simulator running?')
    seen = []
    for ladder in s.ladders['ladders']:
        # Lying ladders (no climbing side) are seen from above, not from the robot's camera.
        if ladder['expected'] == 'PASS' or ladder.get('face_deg') is None:
            continue
        images = []
        stops = [
            (stop, ladder['xyz'], ladder['face_deg'], distance_m, views)
            for stop, distance_m, views in STOPS
        ]
        if ladder.get('label_xyz') is not None:
            stops.append(
                (LABEL_STOP[0], ladder['label_xyz'], ladder['label_facing_deg'], *LABEL_STOP[1:])
            )
        for stop, target, facing_deg, distance_m, views in stops:
            images += take_stop(
                s, teleport, out, f'{ladder["id"]}_{stop}', target, facing_deg, distance_m, views
            )
        print(f'{ladder["id"]} {ladder["type"]}: {ladder["defects"]} label {ladder["label"]}')
        seen.append({**ladder, 'images': images})
    # Each ladder's ground truth with its frames, for captions and later scoring.
    (out / 'tour.json').write_text(json.dumps(seen, indent=1))
    s.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
