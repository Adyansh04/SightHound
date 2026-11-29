"""The outdoor yard's uneven ground: a seeded height grid of undulation, mounds, ruts, curbs and a
ramp to a loading plateau, flattened where the robot starts and where ladders stand.

The world file's ``ground`` section holds the numbers (config/worlds/site_rough.yaml). Pure NumPy,
so the tests check its slopes and steps without Isaac Sim. Lengths in metres, slopes in degrees.
"""

from __future__ import annotations

import numpy as np


def _segment_distance(px: np.ndarray, py: np.ndarray, a, b) -> np.ndarray:
    """Return each grid point's distance to the segment from a to b."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    ab = b - a
    t = np.clip(((px - a[0]) * ab[0] + (py - a[1]) * ab[1]) / max(ab @ ab, 1e-9), 0.0, 1.0)
    return np.hypot(px - (a[0] + t * ab[0]), py - (a[1] + t * ab[1]))


def generate(cfg: dict) -> tuple[np.ndarray, float, tuple[float, float]]:
    """Return the height grid (rows along y, columns along x), its cell size and its origin.

    Args:
        cfg: The world file's ``ground`` section: ``size`` [x, y], ``cell_m``, ``origin`` [x, y],
            ``seed``, ``undulation`` {amplitude_m, wavelengths_m}, ``mounds`` [{xy, height_m,
            radius_m}], ``ruts`` [{points, depth_m, width_m}], ``curbs`` [{from, to, height_m,
            width_m}], ``ramp`` {from, to, width_m, height_m, plateau_m}, ``flat`` [{xy,
            radius_m}].
    """
    cell = float(cfg['cell_m'])
    sx, sy = (float(v) for v in cfg['size'])
    ox, oy = (float(v) for v in cfg['origin'])
    xs = ox + np.arange(int(round(sx / cell)) + 1) * cell
    ys = oy + np.arange(int(round(sy / cell)) + 1) * cell
    px, py = np.meshgrid(xs, ys)
    rng = np.random.default_rng(int(cfg.get('seed', 0)))
    heights = np.zeros_like(px)
    und = cfg.get('undulation', {})
    for wavelength in und.get('wavelengths_m', []):
        angle = rng.uniform(0.0, np.pi)
        phase = rng.uniform(0.0, 2.0 * np.pi)
        k = 2.0 * np.pi / float(wavelength)
        heights += np.sin(k * (px * np.cos(angle) + py * np.sin(angle)) + phase)
    if und.get('wavelengths_m'):
        heights *= float(und['amplitude_m']) / max(np.abs(heights).max(), 1e-9)
    for mound in cfg.get('mounds', []):
        r = float(mound['radius_m'])
        d2 = (px - mound['xy'][0]) ** 2 + (py - mound['xy'][1]) ** 2
        # A smooth bump whose steepest slope stays near height / radius.
        heights += float(mound['height_m']) * np.exp(-d2 / (2.0 * (r / 2.0) ** 2))
    for rut in cfg.get('ruts', []):
        d = np.full_like(px, np.inf)
        for a, b in zip(rut['points'][:-1], rut['points'][1:], strict=True):
            d = np.minimum(d, _segment_distance(px, py, a, b))
        half = float(rut['width_m']) / 2.0
        # A cosine trough: smooth at the rim and at the bottom.
        heights -= float(rut['depth_m']) * 0.5 * (1.0 + np.cos(np.pi * np.clip(d / half, 0, 1)))
    for curb in cfg.get('curbs', []):
        d = _segment_distance(px, py, curb['from'], curb['to'])
        heights = np.where(
            d <= float(curb['width_m']) / 2.0, np.maximum(heights, float(curb['height_m'])), heights
        )
    ramp = cfg.get('ramp')
    if ramp:
        a, b = np.asarray(ramp['from'], dtype=float), np.asarray(ramp['to'], dtype=float)
        length = float(np.linalg.norm(b - a))
        axis = (b - a) / length
        along = (px - a[0]) * axis[0] + (py - a[1]) * axis[1]
        across = np.abs(-(px - a[0]) * axis[1] + (py - a[1]) * axis[0])
        height = float(ramp['height_m'])
        plateau = float(ramp['plateau_m'])
        inside = (
            (across <= float(ramp['width_m']) / 2.0) & (along >= 0.0) & (along <= length + plateau)
        )
        ramp_h = np.where(along <= length, height * along / length, height)
        heights = np.where(inside, np.maximum(heights, ramp_h), heights)
    for pad in cfg.get('flat', []):
        d = np.hypot(px - pad['xy'][0], py - pad['xy'][1])
        r = float(pad['radius_m'])
        level = float(pad.get('height_m', 0.0))
        # Fully flat inside the radius, blending back over another radius.
        w = np.clip((d - r) / r, 0.0, 1.0)
        heights = level + w * (heights - level)
    return heights, cell, (ox, oy)


def slopes_deg(heights: np.ndarray, cell: float) -> np.ndarray:
    """Return the slope at each grid point, degrees."""
    gy, gx = np.gradient(heights, cell)
    return np.degrees(np.arctan(np.hypot(gx, gy)))


def obstacle_mask(cfg: dict, heights: np.ndarray, cell: float, origin) -> np.ndarray:
    """Return where the declared obstacles are (ruts, curbs, the plateau's edge): steps allowed."""
    rows, cols = heights.shape
    px, py = np.meshgrid(origin[0] + np.arange(cols) * cell, origin[1] + np.arange(rows) * cell)
    mask = np.zeros_like(heights, dtype=bool)
    for rut in cfg.get('ruts', []):
        for a, b in zip(rut['points'][:-1], rut['points'][1:], strict=True):
            mask |= _segment_distance(px, py, a, b) <= rut['width_m'] / 2 + 2 * cell
    for curb in cfg.get('curbs', []):
        mask |= (
            _segment_distance(px, py, curb['from'], curb['to']) <= curb['width_m'] / 2 + 2 * cell
        )
    ramp = cfg.get('ramp')
    if ramp:
        a, b = np.asarray(ramp['from'], dtype=float), np.asarray(ramp['to'], dtype=float)
        axis = (b - a) / np.linalg.norm(b - a)
        along = (px - a[0]) * axis[0] + (py - a[1]) * axis[1]
        across = np.abs(-(px - a[0]) * axis[1] + (py - a[1]) * axis[0])
        end = np.linalg.norm(b - a) + float(ramp['plateau_m'])
        near_edge = (np.abs(along - end) < 3 * cell) | (across > ramp['width_m'] / 2 - 3 * cell)
        mask |= (
            near_edge
            & (across <= ramp['width_m'] / 2 + 3 * cell)
            & (along > -3 * cell)
            & (along < end + 3 * cell)
        )
    return mask
