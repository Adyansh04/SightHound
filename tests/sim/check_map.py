"""Checks a saved map against its world's geometry: how far the map's occupied cells near the
world's walls, columns and slabs lie from them, and how much of their outline the map holds. The
map frame is the mapping run's start, close to the world's origin facing +x (where the B2
spawns); a rigid fit to the outlines takes out the map's small overall offset first, so what is
left measures its shape. Runs anywhere with NumPy and PyYAML:

    python3 tests/sim/check_map.py data/sim/runs/<run>/map.yaml site_flat

Prints the fit, the distances (median, 95th percentile) and the share of the outline mapped
(walls show one face from inside, so about half is the most), and exits 1 when the median
exceeds 0.10 m (two cells). The 95th percentile is for information: ladders, timber and
scaffolding standing against a wall count as near it. Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import yaml

WORLDS = Path(__file__).resolve().parents[2] / 'sim/config/worlds'
#: Occupied cells this close to a box's outline are counted as the box, m.
NEAR_M = 0.3
#: An outline point counts as mapped with an occupied cell this close, m.
MAPPED_M = 0.1
MAX_MEDIAN_M = 0.10


def read_map(path: Path) -> tuple[np.ndarray, float, np.ndarray]:
    """Return the occupied cells' centres (N x 2, m), the resolution and the origin."""
    meta = yaml.safe_load(path.read_text())
    raw = (path.parent / meta['image']).read_bytes()
    # A binary PGM: 'P5', width, height, maxval, then the pixels, rows from the top.
    fields, offset = [], 0
    while len(fields) < 4:
        while raw[offset : offset + 1].isspace():
            offset += 1
        end = offset
        while not raw[end : end + 1].isspace():
            end += 1
        fields.append(raw[offset:end])
        offset = end
    width, height = int(fields[1]), int(fields[2])
    pixels = np.frombuffer(raw[offset + 1 : offset + 1 + width * height], np.uint8)
    pixels = pixels.reshape(height, width)[::-1]  # rows from the bottom, as the map's y
    occupied = pixels < 255 * (1.0 - float(meta['occupied_thresh']))
    ys, xs = np.nonzero(occupied)
    res, origin = float(meta['resolution']), np.asarray(meta['origin'][:2], float)
    return np.c_[origin[0] + (xs + 0.5) * res, origin[1] + (ys + 0.5) * res], res, origin


def outlines(world: str, step_m: float) -> list[np.ndarray]:
    """Return each box's outline at the scan's height band, sampled every step_m, m."""
    cfg = yaml.safe_load((WORLDS / f'{world}.yaml').read_text())
    out = []
    for b in cfg.get('boxes') or []:
        c, s = np.asarray(b['centre'], float), np.asarray(b['size'], float)
        lo, hi = c - s / 2, c + s / 2
        # Only what the 2D scan sees: boxes reaching into 0.25 to 1.2 m above the floor.
        if hi[2] < 0.25 or lo[2] > 1.2:
            continue
        xs = np.arange(lo[0], hi[0] + step_m / 2, step_m)
        ys = np.arange(lo[1], hi[1] + step_m / 2, step_m)
        out.append(
            np.vstack(
                [
                    np.c_[xs, np.full_like(xs, lo[1])],
                    np.c_[xs, np.full_like(xs, hi[1])],
                    np.c_[np.full_like(ys, lo[0]), ys],
                    np.c_[np.full_like(ys, hi[0]), ys],
                ]
            )
        )
    return out


def nearest(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Return, per point of a, the distance to the nearest point of b, m."""
    out = np.empty(len(a))
    for start in range(0, len(a), 512):
        d2 = ((a[start : start + 512, None, :] - b[None, :, :]) ** 2).sum(axis=-1)
        out[start : start + 512] = np.sqrt(d2.min(axis=1))
    return out


def closest(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Return, per point of a, the nearest point of b."""
    out = np.empty_like(a)
    for start in range(0, len(a), 512):
        d2 = ((a[start : start + 512, None, :] - b[None, :, :]) ** 2).sum(axis=-1)
        out[start : start + 512] = b[d2.argmin(axis=1)]
    return out


def align(cells: np.ndarray, edge: np.ndarray, rounds: int = 15) -> tuple[np.ndarray, float]:
    """Return the cells moved onto the outlines by a rigid fit (ICP), and its rotation, rad."""
    moved, total = cells.copy(), 0.0
    for _ in range(rounds):
        near = nearest(moved, edge) < NEAR_M
        a, b = moved[near], closest(moved[near], edge)
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
        rotation = vt.T @ np.diag([1.0, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
        moved = (moved - ca) @ rotation.T + cb
        total += float(np.arctan2(rotation[1, 0], rotation[0, 0]))
    return moved, total


def main() -> None:
    cells, res, _ = read_map(Path(sys.argv[1]))
    boxes = outlines(sys.argv[2], res)
    edge = np.vstack(boxes)
    moved, rotation = align(cells, edge)
    shift = moved.mean(axis=0) - cells.mean(axis=0)
    to_edge = nearest(moved, edge)
    near = to_edge[to_edge < NEAR_M]
    mapped = nearest(edge, moved) < MAPPED_M
    report = {
        'fit_rotation_deg': round(float(np.degrees(rotation)), 2),
        'fit_shift_m': [round(float(v), 3) for v in shift],
        'occupied_cells': len(cells),
        'near_boxes': len(near),
        'median_m': round(float(np.median(near)), 3),
        'p95_m': round(float(np.percentile(near, 95)), 3),
        'outline_mapped': round(float(mapped.mean()), 3),
    }
    print(json.dumps(report))
    sys.exit(0 if report['median_m'] <= MAX_MEDIAN_M else 1)


if __name__ == '__main__':
    main()
