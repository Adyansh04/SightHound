"""The outdoor yard stays within what the walking policy handles. From sim/: python3 -m pytest test"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import terrain  # noqa: E402

GROUND = yaml.safe_load(
    (Path(__file__).resolve().parents[1] / 'config/worlds/site_rough.yaml').read_text())['ground']
MAX_SLOPE_DEG = 15.0
MAX_STEP_M = 0.15


def test_slopes_stay_walkable_outside_declared_obstacles():
    heights, cell, origin = terrain.generate(GROUND)
    mask = terrain.obstacle_mask(GROUND, heights, cell, origin)
    slopes = terrain.slopes_deg(heights, cell)
    assert slopes[~mask].max() <= MAX_SLOPE_DEG


def test_curbs_and_plateau_are_steps_the_b2_takes():
    heights, _, _ = terrain.generate(GROUND)
    assert heights.max() <= 0.4 + GROUND['undulation']['amplitude_m'] + 0.45
    for feature in GROUND['curbs']:
        assert feature['height_m'] <= MAX_STEP_M
    for rut in GROUND['ruts']:
        assert rut['depth_m'] <= MAX_STEP_M


def test_spawn_and_ladder_pads_are_flat():
    heights, cell, origin = terrain.generate(GROUND)
    rows, cols = heights.shape
    px, py = np.meshgrid(origin[0] + np.arange(cols) * cell, origin[1] + np.arange(rows) * cell)
    for pad in GROUND['flat']:
        inside = np.hypot(px - pad['xy'][0], py - pad['xy'][1]) <= pad['radius_m']
        assert np.ptp(heights[inside]) < 1e-9


def test_same_seed_same_ground():
    a, _, _ = terrain.generate(GROUND)
    b, _, _ = terrain.generate(GROUND)
    np.testing.assert_array_equal(a, b)
