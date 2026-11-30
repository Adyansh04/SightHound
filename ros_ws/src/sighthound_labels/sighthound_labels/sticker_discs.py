"""Finds the inspection sticker's candidate discs in a frame: the year-coloured centre blob, its
shape, and a radial profile check of the ring and the month band around it."""

from __future__ import annotations

import functools
from dataclasses import dataclass

import cv2
import numpy as np

from sighthound_labels.sticker_settings import BAND_SPAN, CENTRE_RATIO, RING_SPAN, StickerSettings


@dataclass(frozen=True, slots=True)
class Disc:
    """A candidate sticker.

    Args:
        centre: Centre in the image, px (x, y).
        axes: The 2x2 matrix (row-major) taking the unit disc to the sticker's outer edge, px.
        radius_px: Mean outer radius, px.
        hue: The ring colour's OpenCV hue, 0 to 179.
        rgb: The ring colour's median RGB.
        score: How much the disc's radial profile looks like a sticker's, 0 to 1.
    """

    centre: tuple[float, float]
    axes: tuple[float, float, float, float]
    radius_px: float
    hue: float
    rgb: tuple[int, int, int]
    score: float


#: The polar grids the profile check and the centre's colour sample, made once.
RING_RADII = tuple(np.linspace(*RING_SPAN, 3).tolist())
BAND_RADII = tuple(np.linspace(*BAND_SPAN, 5).tolist())
CENTRE_RADII = (0.1, 0.25, 0.35)
PROFILE_ANGLES = tuple(np.arange(0, 360, 6.0).tolist())
CENTRE_ANGLES = tuple(np.arange(0, 360, 20.0).tolist())


def hue_diff(a: float | np.ndarray, b: float | np.ndarray) -> float | np.ndarray:
    """Return the distance between OpenCV hues (0 to 179, circular), elementwise."""
    d = np.abs(a - b) % 180.0
    return np.minimum(d, 180.0 - d)


@functools.cache
def _unit_grid(rad: tuple[float, ...], ang_deg: tuple[float, ...]) -> np.ndarray:
    theta = np.radians(ang_deg)
    return np.stack([np.outer(rad, np.cos(theta)), np.outer(rad, np.sin(theta))], axis=-1)


def sample_polar(
    image: np.ndarray,
    centre: tuple[float, float],
    axes: np.ndarray,
    rad: tuple[float, ...],
    ang_deg: tuple[float, ...],
) -> np.ndarray:
    """Return the image sampled on a polar grid of the unit disc as (radii, angles, 3).

    Args:
        image: The frame, BGR.
        centre: The disc's centre, px.
        axes: The 2x2 matrix taking the unit disc to the sticker's outer edge, px.
        rad: The radii sampled, as fractions of the disc's radius.
        ang_deg: The angles sampled, degrees. Both are tuples so the grid is made once.
    """
    pts = _unit_grid(rad, ang_deg) @ axes.T + np.asarray(centre)
    return cv2.remap(
        image,
        pts[..., 0].astype(np.float32),
        pts[..., 1].astype(np.float32),
        cv2.INTER_CUBIC,
        borderMode=cv2.BORDER_REPLICATE,
    )


def to_hsv(bgr: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(
        np.ascontiguousarray(bgr, dtype=np.uint8).reshape(-1, 1, 3), cv2.COLOR_BGR2HSV
    ).reshape(-1, 3)


def profile_score(
    image: np.ndarray, centre: tuple[float, float], axes: np.ndarray, hue: float, s: StickerSettings
) -> float:
    """Return how well the radial profile matches ring, light band, ring-coloured centre."""
    ring = to_hsv(sample_polar(image, centre, axes, RING_RADII, PROFILE_ANGLES))
    band = to_hsv(sample_polar(image, centre, axes, BAND_RADII, PROFILE_ANGLES))
    ring_ok = (ring[:, 1] >= s.sat_min * 0.8) & (
        hue_diff(ring[:, 0].astype(np.float64), hue) <= s.ring_hue_tol
    )
    band_ok = (band[:, 1] <= s.band_sat_max) & (band[:, 2] >= s.val_min * 2)
    ring_frac, band_frac = float(ring_ok.mean()), float(band_ok.mean())
    # The ring is far more saturated than the paper between it and the centre.
    if np.median(ring[:, 1]) - np.median(band[:, 1]) < s.min_sat_contrast:
        return 0.0
    if ring_frac < s.min_ring_frac or band_frac < s.min_band_frac:
        return 0.0
    return min(ring_frac, 1.0) * 0.6 + min(band_frac / 0.7, 1.0) * 0.4


def find_discs(
    image_bgr: np.ndarray,
    roi: tuple[int, int, int, int] | None = None,
    settings: StickerSettings | None = None,
) -> list[Disc]:
    """Return the candidate stickers in an image, best first.

    The year-coloured centre is a saturated, round blob; its size gives the sticker's radius and
    its shape the squash from perspective. A candidate stays only when the ring colour around it
    and the light month band between match a sticker's radial profile.

    Args:
        image_bgr: The frame, BGR.
        roi: Search region (x0, y0, x1, y1) in px, or None for the whole image.
        settings: Thresholds; defaults when None.
    """
    s = settings or StickerSettings()
    x0, y0 = 0, 0
    img = image_bgr
    if roi is not None:
        h, w = image_bgr.shape[:2]
        x0, y0 = max(int(roi[0]), 0), max(int(roi[1]), 0)
        x1, y1 = min(int(roi[2]), w), min(int(roi[3]), h)
        if x1 - x0 < 4 or y1 - y0 < 4:
            return []
        img = image_bgr[y0:y1, x0:x1]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = ((hsv[..., 1] >= s.sat_min) & (hsv[..., 2] >= s.val_min)).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    order = np.argsort(-stats[1:, cv2.CC_STAT_AREA]) + 1
    found: list[Disc] = []
    tried = 0
    for i in order:
        bw, bh = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
        if min(bw, bh) < s.min_blob_px or max(bw, bh) > s.max_blob_px:
            continue
        # A box longer than any squashed disc's (a brick, a bar) is no sticker: it does not use
        # up the candidates a busy frame allows.
        if max(bw, bh) > s.max_elongation * min(bw, bh):
            continue
        if tried >= s.max_candidates:
            break
        tried += 1
        bx, by = stats[i, cv2.CC_STAT_LEFT], stats[i, cv2.CC_STAT_TOP]
        blob = (labels[by : by + bh, bx : bx + bw] == i).astype(np.uint8)
        contours, _ = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        filled = np.zeros_like(blob)
        # The hull fills the notches that the white year digits cut into the blob's edge.
        cv2.fillConvexPoly(filled, cv2.convexHull(np.vstack(contours)), 1)
        m = cv2.moments(filled, binaryImage=True)
        if m['m00'] < s.min_blob_px**2:
            continue
        cx, cy = m['m10'] / m['m00'], m['m01'] / m['m00']
        cov = np.array([[m['mu20'], m['mu11']], [m['mu11'], m['mu02']]]) / m['m00']
        vals, vecs = np.linalg.eigh(cov)
        if vals[0] <= 0 or np.sqrt(vals[1] / vals[0]) > s.max_elongation:
            continue
        # Symmetric root: undoes the squash without turning the disc.
        axes0 = (vecs @ np.diag(2 * np.sqrt(vals)) @ vecs.T) / CENTRE_RATIO
        centre = (float(cx + bx + x0), float(cy + by + y0))
        # The mask is dilated by blur and eroded by thresholds: try a few sizes.
        ring_hue = None
        best: tuple[float, float, np.ndarray] | None = None
        for k in np.arange(
            s.size_scale_min, s.size_scale_max + s.size_scale_step / 2, s.size_scale_step
        ):
            axes = axes0 * k
            if ring_hue is None:
                px = to_hsv(
                    sample_polar(
                        image_bgr,
                        centre,
                        axes0,
                        CENTRE_RADII,
                        CENTRE_ANGLES,
                    )
                )
                keep = px[:, 1] >= s.sat_min * 0.8
                if keep.sum() < 4:
                    break
                ring_hue = float(np.median(px[keep, 0]))
            score = profile_score(image_bgr, centre, axes, ring_hue, s)
            if best is None or score > best[0]:
                best = (score, k, axes)
        if best is None or best[0] < s.min_disc_score:
            continue
        axes = best[2]
        rgb = np.median(
            sample_polar(image_bgr, centre, axes, RING_RADII, PROFILE_ANGLES).reshape(-1, 3),
            axis=0,
        )[::-1]
        found.append(
            Disc(
                centre=centre,
                axes=tuple(float(v) for v in axes.ravel()),
                radius_px=float(np.sqrt(abs(np.linalg.det(axes)))),
                hue=float(ring_hue),
                rgb=tuple(int(v) for v in rgb),
                score=float(best[0]),
            )
        )
    return sorted(found, key=lambda d: -d.score)
