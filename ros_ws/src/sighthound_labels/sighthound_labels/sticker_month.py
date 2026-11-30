"""The sticker's month: the angle of the punched sector, and the rail that gives "up"."""

from __future__ import annotations

import cv2
import numpy as np

from sighthound_labels.sticker_discs import Disc, sample_polar
from sighthound_labels.sticker_settings import BAND_SPAN, SECTOR_DEG, StickerSettings

GAP_RADII = tuple(np.linspace(*BAND_SPAN, 8).tolist())
GAP_ANGLES = tuple(np.arange(360.0).tolist())


def gap_angle(image: np.ndarray, disc: Disc, s: StickerSettings) -> tuple[float | None, float, str]:
    """Return the punched sector's centre angle (degrees, unit-disc frame, clockwise from +x),
    how clearly it stands out, and the reason when it is not clear."""
    axes = np.array(disc.axes).reshape(2, 2)
    band = sample_polar(image, disc.centre, axes, GAP_RADII, GAP_ANGLES).astype(np.float32)
    flat = band.reshape(-1, 3)
    grey = flat.mean(axis=1)
    paper = np.median(flat[grey >= np.percentile(grey, 60)], axis=0)
    like = (np.linalg.norm(band - paper, axis=-1) < s.paper_tol).mean(axis=0)
    angles = np.arange(360.0)
    win = int(SECTOR_DEG)
    kernel = np.ones(win) / win
    # Circular moving average: wrap by padding.
    padded = np.concatenate([like[-win:], like, like[:win]])
    smooth = np.convolve(padded, kernel, mode='same')[win:-win]
    best = int(np.argmin(smooth))
    far = np.abs(((angles - best + 180) % 360) - 180) >= SECTOR_DEG
    depth = float(np.median(smooth[far]) - smooth[best])
    other = float(smooth[far].min()) - float(smooth[best])
    if depth < s.min_gap_depth:
        return None, depth, 'no clear gap'
    if other < s.min_gap_depth:
        return None, depth, 'more than one gap'
    # The window's argmin is its centre; refine by the weighted centre of the dark bins.
    near = np.abs(((angles - best + 180) % 360) - 180) <= SECTOR_DEG
    dark = (1.0 - like) * near
    centre = np.degrees(np.angle(np.sum(dark * np.exp(1j * np.radians(angles)))))
    return float(centre % 360), depth, ''


def rail_up(
    image: np.ndarray, disc: Disc, up_angle_rad: float, s: StickerSettings
) -> tuple[float, float] | None:
    """Return the direction of the rail around the disc, nearest to `up_angle_rad`, and its
    strength 0 to 1; None when no clear straight edges surround the disc.

    A sticker is stuck along its rail, and an A-frame's rail leans from the world's up. The edges
    around the disc give that direction to a few degrees where the projected up is off by 10 to
    15 degrees. Gradients inside 1.3 radii (the disc itself) are ignored.
    """
    cx, cy = disc.centre
    reach = int(round(s.rail_window_r * disc.radius_px))
    h, w = image.shape[:2]
    x0, x1, y0, y1 = (
        max(int(cx) - reach, 0),
        min(int(cx) + reach + 1, w),
        max(int(cy) - reach, 0),
        min(int(cy) + reach + 1, h),
    )
    grey = cv2.GaussianBlur(
        cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 1.0
    )
    gx, gy = cv2.Sobel(grey, cv2.CV_32F, 1, 0), cv2.Sobel(grey, cv2.CV_32F, 0, 1)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    weight = np.hypot(gx, gy)
    weight[np.hypot(xx - cx, yy - cy) < 1.3 * disc.radius_px] = 0
    weight[weight < s.min_rail_edge] = 0
    if weight.sum() <= 0:
        return None
    doubled = np.sum(weight * np.exp(2j * np.arctan2(gy, gx))) / weight.sum()
    if abs(doubled) < s.min_rail_strength:
        return None
    # The edge runs a quarter turn from its gradient; the axis has two directions: take the
    # one nearer the projected up.
    axis = np.angle(doubled) / 2 + np.pi / 2
    for cand in (axis, axis + np.pi):
        if abs((cand - up_angle_rad + np.pi) % (2 * np.pi) - np.pi) <= np.radians(
            s.max_rail_lean_deg
        ):
            return float((cand + np.pi) % (2 * np.pi) - np.pi), float(abs(doubled))
    return None
