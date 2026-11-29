"""The floor footprint of a box: the smallest rectangle round its corners seen from above.

Pure NumPy, so the world builder (sim/world.py) and the tests share it without Isaac Sim.
"""

from __future__ import annotations

import math

import numpy as np


def footprint(points_xy: np.ndarray, step_deg: float = 0.5) -> dict:
    """Return the smallest rectangle round points on the floor.

    Args:
        points_xy: Points, shape (n, 2), in metres.
        step_deg: The heading search step, in degrees.

    Returns:
        ``xy`` (the centre), ``length_m`` and ``width_m`` (the long side first) and ``yaw_deg``,
        the long side's heading in [-90, 90) degrees.
    """
    angles = np.radians(np.arange(0.0, 180.0, step_deg))
    along = np.stack([np.cos(angles), np.sin(angles)])
    across = np.stack([-np.sin(angles), np.cos(angles)])
    u = points_xy @ along
    v = points_xy @ across
    k = int(np.argmin(np.ptp(u, axis=0) * np.ptp(v, axis=0)))
    centre = (u[:, k].max() + u[:, k].min()) / 2.0 * along[:, k] + (
        v[:, k].max() + v[:, k].min()
    ) / 2.0 * across[:, k]
    length, width, yaw = float(np.ptp(u[:, k])), float(np.ptp(v[:, k])), float(angles[k])
    if width > length:
        length, width, yaw = width, length, yaw + math.pi / 2.0
    yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0
    return {
        'xy': [round(float(c), 3) for c in centre],
        'length_m': round(length, 3),
        'width_m': round(width, 3),
        'yaw_deg': round(math.degrees(yaw), 1),
    }
