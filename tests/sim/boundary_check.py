"""Checks that a run kept inside its keep-in zone `site`: the share of the robot's map poses outside
the zone's polygon after it was added, from the run's GUI state and track (tests/sim/track.py).

    python3 tests/sim/boundary_check.py data/sim/runs/<name> [from_share]

from_share (default 0.5) skips that share of the run's track first, as the zone comes in during
the run. Prints the outside share and the farthest pose outside, m; exits 1 when any pose lies
more than MARGIN_M outside. Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

#: A pose this far outside the polygon still counts as inside: the footprint's centre may lean
#: over the zone's edge while the robot turns near it, m.
MARGIN_M = 0.3


def inside(polygon: np.ndarray, point: np.ndarray) -> bool:
    """Return whether a point lies inside a polygon (ray casting)."""
    x, y = point
    hit = False
    for (x1, y1), (x2, y2) in zip(polygon, np.roll(polygon, -1, axis=0), strict=True):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            hit = not hit
    return hit


def distance_out(polygon: np.ndarray, point: np.ndarray) -> float:
    """Return a point's distance to the polygon's boundary, m."""
    a, b = polygon, np.roll(polygon, -1, axis=0)
    ab = b - a
    t = np.clip(
        np.einsum("ij,ij->i", point - a, ab) / np.einsum("ij,ij->i", ab, ab), 0.0, 1.0
    )
    return float(np.min(np.linalg.norm(a + t[:, None] * ab - point, axis=1)))


def main() -> None:
    run = Path(sys.argv[1])
    from_share = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
    zones = [
        z
        for f in (run / "gui" / "state" / "zones").glob("*.json")
        for z in json.loads(f.read_text())
    ]
    site = next((z for z in zones if z.get("name") == "site"), None)
    if site is None:
        sys.exit("no keep-in zone `site` in the run")
    polygon = np.asarray(site["polygon"], dtype=float)
    poses = [json.loads(line) for line in (run / "track.jsonl").open()]
    poses = np.asarray(
        [(p["x"], p["y"]) for p in poses if p["k"] == "map"], dtype=float
    )
    poses = poses[int(len(poses) * from_share) :]
    out = [distance_out(polygon, p) for p in poses if not inside(polygon, p)]
    far = max(out, default=0.0)
    print(
        f"{len(poses)} map poses after {from_share:.0%} of the run: {len(out)} outside "
        f"`site`, farthest {far:.2f} m"
    )
    sys.exit(1 if far > MARGIN_M else 0)


if __name__ == "__main__":
    main()
