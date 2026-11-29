"""calibrate.py recovers a known camera from rendered views of the board.

python3 -m pytest tests/robot/calibration/test_calibration.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from board import INNER, SQUARE_M, Board  # noqa: E402
from calibrate import choose, corner_shift_px, fit  # noqa: E402

SIZE = (1280, 720)
#: The camera rendered: a wide pinhole lens with mild barrel distortion.
K = np.array([[520.0, 0.0, 646.0], [0.0, 521.0, 355.0], [0.0, 0.0, 1.0]])
D = np.array([-0.08, 0.02, 0.0005, -0.0004, 0.0])
#: Board texture resolution, px per metre.
PX_PER_M = 4000.0
MARGIN_M = 0.03


def texture() -> np.ndarray:
    """Return the board's squares with a white margin, grey uint8."""
    cols, rows = INNER[0] + 1, INNER[1] + 1
    square_px = int(SQUARE_M * PX_PER_M)
    margin_px = int(MARGIN_M * PX_PER_M)
    board = np.full(
        (rows * square_px + 2 * margin_px, cols * square_px + 2 * margin_px), 255, np.uint8
    )
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                y, x = margin_px + r * square_px, margin_px + c * square_px
                board[y : y + square_px, x : x + square_px] = 0
    return board


def render(tex: np.ndarray, rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    """Render the board seen by the camera K, D from a pose (board in the camera frame)."""
    u, v = np.meshgrid(np.arange(SIZE[0], dtype=np.float32), np.arange(SIZE[1], dtype=np.float32))
    pixels = np.stack([u, v], axis=-1).reshape(-1, 1, 2)
    rays = cv2.undistortPoints(pixels, K, D).reshape(-1, 2)
    rays = np.c_[rays, np.ones(len(rays))]
    rotation, _ = cv2.Rodrigues(rvec)
    normal, origin = rotation[:, 2], tvec.reshape(3)
    depth = (normal @ origin) / (rays @ normal)
    points = rays * depth[:, None] - origin
    board_xy = points @ rotation[:, :2]
    # The texture's first square's corner sits at the margin; the board's corner (0, 0) is the
    # first inner corner, one square in.
    offset_px = MARGIN_M * PX_PER_M + SQUARE_M * PX_PER_M
    map_x = (board_xy[:, 0] * PX_PER_M + offset_px).reshape(SIZE[1], SIZE[0]).astype(np.float32)
    map_y = (board_xy[:, 1] * PX_PER_M + offset_px).reshape(SIZE[1], SIZE[0]).astype(np.float32)
    behind = (depth <= 0).reshape(SIZE[1], SIZE[0])
    image = cv2.remap(tex, map_x, map_y, cv2.INTER_AREA, borderValue=180)
    image[behind] = 180
    return image


def test_a_known_camera_is_recovered_from_rendered_views():
    rng = np.random.default_rng(3)
    tex = texture()
    board = Board()
    hits = []
    centre = np.array([INNER[0], INNER[1]]) * SQUARE_M / 2
    for _ in range(40):
        # The board 0.35 to 0.8 m away, anywhere in the view, tilted up to 35 degrees.
        distance = rng.uniform(0.35, 0.8)
        aim = np.array(
            [
                rng.uniform(-0.9, 0.9) * SIZE[0] / 2 / K[0, 0],
                rng.uniform(-0.8, 0.8) * SIZE[1] / 2 / K[1, 1],
                1.0,
            ]
        )
        position = aim / np.linalg.norm(aim) * distance
        rvec = rng.uniform(-0.6, 0.6, 3) * np.array([1.0, 1.0, 0.5])
        rotation, _ = cv2.Rodrigues(rvec)
        tvec = position - rotation @ np.r_[centre, 0.0]
        found = board.detect(render(tex, rvec, tvec))
        if found is not None:
            hits.append(found)
    assert len(hits) >= 15
    fits = [fit(m, hits, SIZE) for m in ('plumb_bob', 'rational_polynomial', 'equidistant')]
    chosen = choose(fits)
    assert chosen.rms_px < 0.3
    # 1 % of the focal lengths, 3 px of the centre.
    assert abs(chosen.k[0, 0] - K[0, 0]) < 5.2 and abs(chosen.k[1, 1] - K[1, 1]) < 5.2
    assert abs(chosen.k[0, 2] - K[0, 2]) < 3.0 and abs(chosen.k[1, 2] - K[1, 2]) < 3.0
    assert corner_shift_px(chosen, SIZE) > 2.0  # the barrel distortion is told apart
