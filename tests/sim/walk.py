"""Walks the simulated B2 straight for over 20 m at 0.6 m/s through Unitree's sport API only, and
checks its speed and how straight it went (the plan's long-walk check). Run like scenario.py, in
the stack container while the simulator runs:

    python3 tests/sim/walk.py data/sim/runs/<name>

Sim-only test tooling, so Python.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scenario import Scenario  # noqa: E402

SPEED_MPS = 0.6
DURATION_S = 38.0


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/sim/runs/latest')
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    s = Scenario(out)
    s.spin_for(3.0)
    if s.state is None or s.odom is None:
        raise SystemExit('No /sportmodestate or ground truth: is the simulator running?')
    s.call(1002)
    p_start, yaw0 = s.pose()
    steps = int(DURATION_S * 10)
    for k in range(steps):
        if k == 30:  # the speed counts once the B2 has got going
            p_a, _ = s.pose()
        s.call(1008, {'x': SPEED_MPS, 'y': 0.0, 'z': 0.0}, noreply=True)
        s.spin_for(0.1)
    p_end, yaw_end = s.pose()
    s.call(1003)
    s.spin_for(1.5)
    heading = np.array([math.cos(yaw0), math.sin(yaw0)])
    travel = (p_end - p_start)[:2]
    report = {
        'distance_m': float(np.linalg.norm(travel)),
        'speed_mps': float(np.linalg.norm((p_end - p_a)[:2]) / (DURATION_S - 3.0)),
        'sideways_m': float(abs(heading[0] * travel[1] - heading[1] * travel[0])),
        'heading_change_rad': float(math.atan2(math.sin(yaw_end - yaw0), math.cos(yaw_end - yaw0))),
        'final_mode': int(s.state.mode),
    }
    report['pass'] = {
        'over_20m': report['distance_m'] >= 20.0,
        'speed_within_15pct': abs(report['speed_mps'] - SPEED_MPS) <= 0.15 * SPEED_MPS,
        'still_standing': report['final_mode'] in (1, 3),
    }
    (out / 'walk.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))
    s.destroy_node()
    rclpy.shutdown()
    if not all(report['pass'].values()):
        raise SystemExit(f'Walk checks failed: {[k for k, v in report["pass"].items() if not v]}')


if __name__ == '__main__':
    main()
