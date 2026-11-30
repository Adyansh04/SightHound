"""Rotations the gates read from messages."""

from __future__ import annotations

import math


def yaw_of(q) -> float:
    """Return the yaw (rad) of a quaternion with x, y, z and w attributes."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
