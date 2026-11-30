"""A world's keep-out zones and named places as NervROS ``[[geofence.zone]]`` and ``[[place]]``
entries.

The world file lists the zones in the world frame (``keepout``); the map frame's origin and heading
are
those of the robot's start (``robot_start``), where FAST-LIO and the odometry begin. Print them
with ``python3 sim/zones.py <world>`` and add them to a NervROS profile. The places (``places``:
name,
aliases and a map-frame pose) are the spots the operator names in that world. Sim-only tooling, so
Python.
"""

from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

import yaml


def map_frame_zones(world_cfg: dict) -> list[dict]:
    """Return the world's keepout zones with their polygons in the map frame (m, rounded to cm)."""
    start = world_cfg.get('robot_start', {'xy': [0.0, 0.0], 'yaw_deg': 0.0})
    (x0, y0), yaw = start['xy'], math.radians(float(start['yaw_deg']))
    c, s = math.cos(yaw), math.sin(yaw)
    return [
        {
            **zone,
            'polygon': [
                [round(c * (x - x0) + s * (y - y0), 2), round(-s * (x - x0) + c * (y - y0), 2)]
                for x, y in zone['polygon']
            ],
        }
        for zone in world_cfg.get('keepout', [])
    ]


def to_toml(zones: list[dict], places: list[dict] = ()) -> str:
    """Return the zones as ``[[geofence.zone]]`` tables and the places as ``[[place]]`` tables."""
    tables = [
        f'[[geofence.zone]]\nname = "{z["name"]}"\npolygon = {z["polygon"]}\n'
        + ('keep_in = true\n' if z.get('keep_in') else '')
        for z in zones
    ]
    tables += [
        f'[[place]]\nname = "{p["name"]}"\naliases = {json.dumps(p["aliases"])}\n'
        f'pose = {{ x = {p["pose"]["x"]}, y = {p["pose"]["y"]}, yaw = {p["pose"]["yaw"]} }}\n'
        for p in places
    ]
    return '\n'.join(tables)


def write_profile(world_cfg: dict, base: Path, out: Path) -> Path:
    """Write the NervROS profile ``base`` plus the world's zones into the folder ``out``, and return
    it.

    The profile's own files (persona, models, review rules) are linked beside it, since it names
    them relative to itself (its `../` paths become absolute). The world's zones apply to its runs
    only, not to the shared profile.
    """
    out.mkdir(parents=True, exist_ok=True)
    for sibling in base.parent.iterdir():
        link = out / sibling.name
        if sibling != base and not link.exists() and sibling.name != 'eval':
            link.symlink_to(sibling)
    profile = out / base.name
    # Paths that climb out of the profile's folder (the message packages, the URDF) made absolute.
    text = re.sub(
        r'"(\.\./[^"]*)"', lambda m: f'"{(base.parent / m[1]).resolve()}"', base.read_text()
    )
    extra = to_toml(map_frame_zones(world_cfg), world_cfg.get('places', []))
    profile.write_text(text.rstrip('\n') + '\n\n' + extra)
    return profile


if __name__ == '__main__':
    path = Path(__file__).resolve().parent / 'config/worlds' / f'{sys.argv[1]}.yaml'
    cfg = yaml.safe_load(path.read_text())
    print(to_toml(map_frame_zones(cfg), cfg.get('places', [])))
