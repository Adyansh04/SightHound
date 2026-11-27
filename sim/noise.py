"""Sensor error models of the simulated B2: what the real sensors report instead of the truth.

Pure NumPy, so the tests run without Isaac Sim. Sim-only, so Python.
"""

from __future__ import annotations

import numpy as np


def stereo_depth_mm(z_m: np.ndarray, fx_px: float, noise: dict,
                    rng: np.random.Generator) -> np.ndarray:
    """Return a true depth image as a D435-class stereo camera reports it: 16-bit millimetres.

    The error grows with the square of the range (sigma = z^2 * subpixel / (fx * baseline));
    pixels at depth edges, outside [min_m, max_m] or with no hit (inf, nan) read 0, no data.

    Args:
        z_m: Distance to the image plane per pixel, metres.
        fx_px: Focal length, pixels.
        noise: The profile's depth_noise: baseline_m, subpixel_px, min_m, max_m, edge_ratio.
        rng: Random numbers for the error.
    """
    finite = np.isfinite(z_m)
    z = np.where(finite, z_m, 0.0).astype(np.float32)
    sigma = z * z * np.float32(noise['subpixel_px'] / (fx_px * noise['baseline_m']))
    noisy = z + rng.standard_normal(z.shape, dtype=np.float32) * sigma
    gy, gx = np.gradient(z)
    edge = (np.abs(gx) + np.abs(gy)) > noise['edge_ratio'] * np.maximum(z, 1e-3)
    valid = finite & (z >= noise['min_m']) & (z <= noise['max_m']) & ~edge
    return np.where(valid, np.clip(noisy * 1000.0, 1.0, 65535.0), 0.0).astype(np.uint16)
