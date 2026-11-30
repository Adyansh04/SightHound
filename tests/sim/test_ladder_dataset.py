"""Tests of the ladder dataset's stations, by the inspection's rule, on synthetic maps.

python3 -m pytest tests/sim/test_ladder_dataset.py   # in the stack container (rclpy imports)
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from ladder_dataset import OFF_MAP, MapLookup, gt_stations, station_rule, true_box_px
from nav_msgs.msg import OccupancyGrid

RULE = station_rule()
STEP_M = 0.025
#: A step ladder at the origin, 0.9 m deep along x, 0.5 m wide, 2 m tall, climbed from +x.
UPRIGHT = {
    'id': 'L1',
    'face_deg': 0.0,
    'box_m': [[-0.45, -0.25, 0.0], [0.45, 0.25, 2.0]],
    'footprint': {'xy': [0.0, 0.0], 'yaw_deg': 0.0, 'length_m': 0.9, 'width_m': 0.5},
}


def open_floor(points: np.ndarray) -> np.ndarray:
    return np.zeros(len(points), np.int16)


def wall_behind(points: np.ndarray) -> np.ndarray:
    """A wall filling x < -1.0 m, behind the ladder's back."""
    return np.where(points[:, 0] < -1.0, 100, 0).astype(np.int16)


def test_upright_on_open_floor_gets_the_five_stations() -> None:
    stations, _ = gt_stations(UPRIGHT, open_floor, RULE, STEP_M)
    assert [s['role'] for s in stations] == ['front', 'left', 'top', 'back', 'right']
    front = stations[0]
    reach = 0.45 + RULE['near_gap_m'] + RULE['camera_ahead_m']
    np.testing.assert_allclose(front['xy'], [reach, 0.0], atol=1e-9)
    assert front['yaw'] == pytest.approx(math.pi)
    assert front['postures'] == ['look_down', 'neutral', 'look_up']
    top = stations[2]
    assert top['top_in_view'] and top['postures'] == ['look_up']
    assert np.linalg.norm(top['xy']) >= RULE['min_standoff_m']


def test_wall_behind_drops_the_back_station_only() -> None:
    stations, dropped = gt_stations(UPRIGHT, wall_behind, RULE, STEP_M)
    assert [s['role'] for s in stations] == ['front', 'left', 'top', 'right']
    assert 'cannot stand' in dropped


def test_lying_ladder_gets_both_long_sides() -> None:
    lying = dict(
        UPRIGHT,
        face_deg=None,
        box_m=[[-1.0, -0.25, 0.0], [1.0, 0.25, 0.15]],
        footprint={'xy': [0.0, 0.0], 'yaw_deg': 0.0, 'length_m': 2.0, 'width_m': 0.5},
    )
    stations, _ = gt_stations(lying, open_floor, RULE, STEP_M)
    assert [s['role'] for s in stations] == ['left', 'right']
    assert [s['postures'] for s in stations] == [['neutral', 'look_down']] * 2
    assert all(abs(s['xy'][0]) < 1e-9 and abs(s['xy'][1]) > 1.0 for s in stations)


def camera_looking_along_x(x_m: float) -> dict:
    """A 640 x 480 camera at (x_m, 0, 1) looking along +x (optical z), fx 400."""
    world_from_camera = np.eye(4)
    world_from_camera[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
    world_from_camera[:3, 3] = [x_m, 0.0, 1.0]
    return {
        'fx': 400.0,
        'fy': 400.0,
        'cx': 320.0,
        'cy': 240.0,
        'width': 640,
        'height': 480,
        'world_from_camera': world_from_camera.tolist(),
    }


def test_true_box_is_clipped_to_the_image_close_up_and_none_out_of_view() -> None:
    corners = np.array([[x, y, z] for x in (2.0, 2.4) for y in (-0.3, 0.3) for z in (0.0, 3.0)])
    far = true_box_px(corners, camera_looking_along_x(-6.0))
    assert far is not None and far[1] > 0 and far[3] < 480
    near = true_box_px(corners, camera_looking_along_x(1.2))
    assert near is not None and near[1] == 0.0 and near[3] == 480
    assert true_box_px(corners, camera_looking_along_x(3.0)) is None


def test_map_lookup_reads_cells_from_the_origin_and_flags_off_map() -> None:
    grid = OccupancyGrid()
    grid.info.width, grid.info.height, grid.info.resolution = 4, 3, 0.5
    grid.info.origin.position.x, grid.info.origin.position.y = -1.0, -1.0
    grid.info.origin.orientation.w = 1.0
    cells = np.zeros((3, 4), np.int8)
    cells[2, 3] = 100
    grid.data = cells.ravel().tolist()
    lookup = MapLookup(grid, lambda xy: np.atleast_2d(xy))
    values = lookup(np.array([[0.75, 0.25], [-0.9, -0.9], [5.0, 0.0]]))
    assert values.tolist() == [100, 0, OFF_MAP]
