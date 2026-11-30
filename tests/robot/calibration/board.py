"""The calibration board, the Zivid ZVD-CB01 (7 x 8 squares of 30 mm on a rigid plate, 6 x 7
inner corners), and its detection with OpenCV's sector-based checkerboard finder (sub-pixel
corners; OpenCV 4.6 in the stack image and 4.7+ on a laptop alike).

The board's ArUco marker and holes are not used: the 42 corners are found whole or not at all.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

#: Inner corners across and down the board's squares (7 x 8 squares).
INNER = (6, 7)
#: The ZVD-CB01's squares, m.
SQUARE_M = 0.030
FLAGS = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE


@dataclass(frozen=True, slots=True)
class Detection:
    """The board's inner corners found in one image.

    Args:
        ids: Corner ids, row by row, shape (n,).
        image_points: Their pixel positions, shape (n, 2), float32.
        object_points: Their positions on the board, metres, shape (n, 3), float32 (z = 0).
    """

    ids: np.ndarray
    image_points: np.ndarray
    object_points: np.ndarray


class Board:
    """The checkerboard at a given square size, with a detector for it.

    Args:
        square_m: The square's side, metres (30 mm on the ZVD-CB01).
    """

    def __init__(self, square_m: float = SQUARE_M) -> None:
        if not 0.005 < square_m < 0.5:
            raise ValueError(f'square_m {square_m} is not a plausible square side in metres')
        self.square_m = square_m
        cols, rows = INNER
        grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2).astype(np.float32) * square_m
        #: Every inner corner, row by row, metres.
        self.corners_m = np.c_[grid, np.zeros(len(grid), dtype=np.float32)]

    def detect(self, gray: np.ndarray, min_corners: int = 0) -> Detection | None:
        """Find the board's inner corners in a grey image.

        Args:
            gray: The image, uint8.
            min_corners: Unused: a checkerboard is found whole or not at all.

        Returns:
            All 42 corners, or None when the whole board is not in view.
        """
        del min_corners
        found, corners = cv2.findChessboardCornersSB(gray, INNER, flags=FLAGS)
        if not found:
            return None
        points = corners.reshape(-1, 2).astype(np.float32)
        return Detection(
            ids=np.arange(len(points), dtype=np.int32),
            image_points=points,
            object_points=self.corners_m,
        )
