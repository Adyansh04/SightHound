"""The gates' shared helpers: how a ladder stands from the truth, and a gate that checked
nothing."""

from __future__ import annotations

from gatekit.geometry import yaw_of
from gatekit.ladders import category
from gatekit.report import finish


class Quaternion:
    """A quaternion with the attributes of a ROS message."""

    def __init__(self, x: float, y: float, z: float, w: float) -> None:
        self.x, self.y, self.z, self.w = x, y, z, w


def test_fallen_over_onto_its_side_is_lying_whatever_the_text_says() -> None:
    assert category({'face_deg': None, 'placement': 'fallen over onto its side'}) == 'lying'


def test_category_of_a_ladder_with_a_climbing_side_follows_its_placement() -> None:
    standing = {'face_deg': 0.0}
    assert category({**standing, 'placement': 'folded, leaning on a column'}) == 'folded'
    assert category({**standing, 'placement': 'leaning on the scaffold'}) == 'leaning'
    assert category({**standing, 'placement': 'open as an A-frame'}) == 'standing'


def test_yaw_of_a_quarter_turn_about_z() -> None:
    assert abs(yaw_of(Quaternion(0.0, 0.0, 0.7071068, 0.7071068)) - 1.5707963) < 1e-6


def test_a_gate_that_checked_nothing_fails() -> None:
    assert finish('gate', 0, {}) == 1
    assert finish('gate', 3, {}) == 0
    assert finish('gate', 3, {'L1': ['x']}) == 1
