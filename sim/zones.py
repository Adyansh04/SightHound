"""A world's keep-out zones as NervROS ``[[geofence.zone]]`` entries in the map frame.

The world file lists them in the world frame (``keepout``); the map frame's origin and heading are
those of the robot's start (``robot_start``), where FAST-LIO and the odometry begin. Print them
with ``python3 sim/zones.py <world>`` and add them to a NervROS profile. Sim-only tooling, so Python.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import yaml


def map_frame_zones(world_cfg: dict) -> list[dict]:
    """Return the world's keepout zones with their polygons in the map frame (m, rounded to cm)."""
    start = world_cfg.get('robot_start', {'xy': [0.0, 0.0], 'yaw_deg': 0.0})
    (x0, y0), yaw = start['xy'], math.radians(float(start['yaw_deg']))
    c, s = math.cos(yaw), math.sin(yaw)
    return [{**zone, 'polygon': [[round(c * (x - x0) + s * (y - y0), 2),
                                  round(-s * (x - x0) + c * (y - y0), 2)]
                                 for x, y in zone['polygon']]}
            for zone in world_cfg.get('keepout', [])]


def to_toml(zones: list[dict]) -> str:
    """Return the zones as ``[[geofence.zone]]`` tables."""
    return '\n'.join(
        f'[[geofence.zone]]\nname = "{z["name"]}"\npolygon = {z["polygon"]}\n'
        + ('keep_in = true\n' if z.get('keep_in') else '') for z in zones)


if __name__ == '__main__':
    path = Path(__file__).resolve().parent / 'config/worlds' / f'{sys.argv[1]}.yaml'
    print(to_toml(map_frame_zones(yaml.safe_load(path.read_text()))))
