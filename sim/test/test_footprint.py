"""Tests for the floor footprint of a box (sim/footprint.py)."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from footprint import footprint  # noqa: E402


def corners(cx: float, cy: float, length: float, width: float, yaw_deg: float) -> np.ndarray:
    """Return a box's eight corners seen from above (each corner twice, top and bottom)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    xy = [(cx + a * c - b * s, cy + a * s + b * c)
          for a in (-length / 2, length / 2) for b in (-width / 2, width / 2)]
    return np.array(xy * 2)


@pytest.mark.parametrize('yaw_deg', [0.0, 30.0, 89.0, 120.0, -45.0])
def test_footprint_of_a_rotated_box(yaw_deg: float) -> None:
    result = footprint(corners(2.0, -1.0, 3.0, 1.0, yaw_deg))
    assert result['xy'] == pytest.approx([2.0, -1.0], abs=0.01)  # 1 cm
    assert result['length_m'] == pytest.approx(3.0, abs=0.01)
    assert result['width_m'] == pytest.approx(1.0, abs=0.01)
    expected = (yaw_deg + 90.0) % 180.0 - 90.0
    assert result['yaw_deg'] == pytest.approx(expected, abs=0.5)


def test_footprint_puts_the_long_side_first() -> None:
    result = footprint(corners(0.0, 0.0, 0.6, 1.0, 0.0))
    assert result['length_m'] == pytest.approx(1.0, abs=0.01)
    assert result['yaw_deg'] == pytest.approx(-90.0, abs=0.5)
