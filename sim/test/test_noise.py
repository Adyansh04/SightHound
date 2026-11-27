"""The stereo depth model reports millimetres with range-dependent error, holes where it should."""

import numpy as np
import pytest
from noise import stereo_depth_mm

NOISE = {'baseline_m': 0.05, 'subpixel_px': 0.08, 'min_m': 0.28, 'max_m': 6.0, 'edge_ratio': 0.08}


def test_flat_wall_reads_its_distance_with_the_d435_error():
    rng = np.random.default_rng(0)
    for z in (1.0, 3.0):
        mm = stereo_depth_mm(np.full((200, 200), z, np.float32), 425.0, NOISE, rng)
        sigma_mm = z * z * 0.08 / (425.0 * 0.05) * 1000
        assert mm.mean() == pytest.approx(z * 1000, abs=1.0)
        assert mm.astype(float).std() == pytest.approx(sigma_mm, rel=0.1)


def test_no_hit_too_near_too_far_and_edges_read_zero():
    z = np.full((10, 10), 2.0, np.float32)
    z[0, 0], z[0, 1], z[0, 2] = np.inf, 0.1, 9.0
    z[5:, :] = 4.0  # a step from 2 m to 4 m across row 5
    mm = stereo_depth_mm(z, 425.0, NOISE, np.random.default_rng(1))
    assert mm.dtype == np.uint16
    assert (mm[0, :3] == 0).all()
    assert (mm[4:6, 3:] == 0).all()
    assert (mm[8:, 3:] > 3800).all()
