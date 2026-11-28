"""The inspection sticker's due date, read geometrically from small round discs in photos.

A sticker ("Pruefplakette", 40 mm across) is a ring of months 1 to 12 around a centre that holds
the 2-digit year; the due month's sector is punched out, so the rail shows through. In an
evidence frame it is 20 to 60 px across: the month numbers cannot be read, but the punched sector
can be found. `find_discs` finds candidate discs, `read_disc` takes the month from the gap's angle
against the image of "up" and the year from the centre digits (large discs only) and the ring
colour, and `aggregate` combines a ladder's frames. Every function is pure and needs no ROS. A
value that is not clear is not returned: a missing month is better than a wrong one.
"""

from __future__ import annotations

import subprocess
from dataclasses import asdict, dataclass, fields
from typing import Any

import cv2
import numpy as np

from sighthound_labels.fields import FieldValue

#: The centre disc's radius as a fraction of the sticker's radius (drawing: 90 of 200 units).
CENTRE_RATIO = 0.45
#: The coloured outer ring, as fractions of the radius (166 to 200 of 200).
RING_SPAN = (0.88, 0.97)
#: The white month band's span used to find the gap: inside the ring, over the month numbers.
BAND_SPAN = (0.55, 0.80)
#: The punched sector's width, degrees.
SECTOR_DEG = 30.0


@dataclass(frozen=True, slots=True)
class StickerSettings:
    """Every threshold of the sticker reader; `config/labels.yaml` (`sticker:`) holds the values.

    How each was tuned is in that file; a rectified disc is sampled at `rect_px` per radius.
    """

    sat_min: int = 90
    val_min: int = 40
    min_blob_px: float = 4.0
    max_blob_px: float = 90.0
    max_elongation: float = 2.0
    max_candidates: int = 30
    ring_hue_tol: float = 14.0
    min_ring_frac: float = 0.55
    min_band_frac: float = 0.35
    band_sat_max: int = 90
    min_sat_contrast: float = 70.0
    min_disc_score: float = 0.75
    paper_tol: float = 60.0
    min_gap_depth: float = 0.30
    up_uncertainty_deg: float = 8.0
    rail_window_r: float = 3.0
    min_rail_strength: float = 0.45
    min_rail_edge: float = 12.0
    max_rail_lean_deg: float = 30.0
    rail_uncertainty_deg: float = 6.0
    min_year_disc_px: float = 48.0
    rect_px: int = 100
    digit_min_conf: float = 60.0
    digit_turn_deg: float = 6.0
    min_year: int = 2024
    max_year: int = 2040
    colour_hue_tol: float = 10.0
    tesseract_lang: str = 'eng'
    year_colours: tuple[tuple[int, tuple[int, int, int]], ...] = ()

    @classmethod
    def from_config(cls, cfg: dict[str, Any] | None) -> StickerSettings:
        """Return the settings of a `sticker:` block; keys it lacks keep their defaults."""
        cfg = dict(cfg or {})
        known = {f.name for f in fields(cls)}
        unknown = set(cfg) - known
        if unknown:
            raise ValueError(f'Unknown sticker settings {sorted(unknown)}')
        if 'year_colours' in cfg:
            cfg['year_colours'] = tuple(
                (int(c['year']), tuple(int(v) for v in c['rgb'])) for c in cfg['year_colours']
            )
        return cls(**cfg)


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


@dataclass(slots=True)
class StickerReading:
    """What one frame's disc gave; None marks a part not read, `reason` why.

    Args:
        disc: The disc read, or None when none was found.
        month: The due month 1 to 12.
        gap_deg: The gap's angle against up, degrees clockwise, in the disc's own frame.
        gap_depth: How much less paper-like the gap is than the rest of the band, 0 to 1.
        month_reason: Why the month is None.
        year_digits: The year read from the centre digits.
        digit_conf: Tesseract's confidence, 0 to 100.
        year_colour: The year the ring colour names in the settings table.
        year_reason: Why the digits are None.
        rail_deg: The rail's direction in the image that was taken as up, when the edges around
            the disc gave one.
    """

    disc: Disc | None = None
    month: int | None = None
    gap_deg: float | None = None
    gap_depth: float = 0.0
    month_reason: str = 'no disc'
    year_digits: int | None = None
    digit_conf: float = 0.0
    year_colour: int | None = None
    year_reason: str = 'no disc'
    rail_deg: float | None = None

    def to_log(self) -> dict[str, Any]:
        """Return everything seen, for `label_log.json`."""
        out = asdict(self)
        if self.disc:
            out['disc'] = {
                'centre': [round(v, 1) for v in self.disc.centre],
                'radius_px': round(self.disc.radius_px, 1),
                'rgb': list(self.disc.rgb),
                'score': round(self.disc.score, 3),
            }
        for key in ('gap_deg', 'gap_depth', 'digit_conf'):
            out[key] = None if out[key] is None else round(float(out[key]), 2)
        return out


def _hue_diff(a: float, b: float) -> float:
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def _sample(
    image: np.ndarray,
    centre: tuple[float, float],
    axes: np.ndarray,
    rad: np.ndarray,
    ang_deg: np.ndarray,
) -> np.ndarray:
    """Return the image sampled on a polar grid of the unit disc as (radii, angles, 3)."""
    theta = np.radians(ang_deg)
    unit = np.stack([np.outer(rad, np.cos(theta)), np.outer(rad, np.sin(theta))], axis=-1)
    pts = unit @ axes.T + np.asarray(centre)
    return cv2.remap(
        image,
        pts[..., 0].astype(np.float32),
        pts[..., 1].astype(np.float32),
        cv2.INTER_CUBIC,
        borderMode=cv2.BORDER_REPLICATE,
    )


def _hsv(bgr: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(
        np.ascontiguousarray(bgr, dtype=np.uint8).reshape(-1, 1, 3), cv2.COLOR_BGR2HSV
    ).reshape(-1, 3)


def _profile_score(
    image: np.ndarray, centre: tuple[float, float], axes: np.ndarray, hue: float, s: StickerSettings
) -> float:
    """Return how well the radial profile matches ring, light band, ring-coloured centre."""
    angles = np.arange(0, 360, 6.0)
    ring = _hsv(_sample(image, centre, axes, np.linspace(*RING_SPAN, 3), angles))
    band = _hsv(_sample(image, centre, axes, np.linspace(*BAND_SPAN, 5), angles))
    ring_ok = (ring[:, 1] >= s.sat_min * 0.8) & (
        np.array([_hue_diff(h, hue) for h in ring[:, 0]]) <= s.ring_hue_tol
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
        for k in np.arange(0.8, 2.31, 0.05):
            axes = axes0 * k
            if ring_hue is None:
                px = _hsv(
                    _sample(
                        image_bgr,
                        centre,
                        axes0,
                        np.array([0.1, 0.25, 0.35]),
                        np.arange(0, 360, 20.0),
                    )
                )
                keep = px[:, 1] >= s.sat_min * 0.8
                if keep.sum() < 4:
                    break
                ring_hue = float(np.median(px[keep, 0]))
            score = _profile_score(image_bgr, centre, axes, ring_hue, s)
            if best is None or score > best[0]:
                best = (score, k, axes)
        if best is None or best[0] < s.min_disc_score:
            continue
        axes = best[2]
        rgb = np.median(
            _sample(
                image_bgr, centre, axes, np.linspace(*RING_SPAN, 3), np.arange(0, 360, 6.0)
            ).reshape(-1, 3),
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


def _gap_angle(
    image: np.ndarray, disc: Disc, s: StickerSettings
) -> tuple[float | None, float, str]:
    """Return the punched sector's centre angle (degrees, unit-disc frame, clockwise from +x),
    how clearly it stands out, and the reason when it is not clear."""
    axes = np.array(disc.axes).reshape(2, 2)
    angles = np.arange(360.0)
    band = _sample(image, disc.centre, axes, np.linspace(*BAND_SPAN, 8), angles).astype(np.float32)
    flat = band.reshape(-1, 3)
    grey = flat.mean(axis=1)
    paper = np.median(flat[grey >= np.percentile(grey, 60)], axis=0)
    like = (np.linalg.norm(band - paper, axis=-1) < s.paper_tol).mean(axis=0)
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


def _tesseract_digits(gray: np.ndarray, lang: str) -> tuple[str, float]:
    # --psm 7 (one line) read 15 of 15 two-digit crops at 60 px where --psm 8 read 6.
    ok, png = cv2.imencode('.png', gray)
    if not ok:
        return '', 0.0
    cmd = [
        'tesseract',
        'stdin',
        'stdout',
        '-l',
        lang,
        '--psm',
        '7',
        '-c',
        'tessedit_char_whitelist=0123456789',
        'tsv',
    ]
    try:
        done = subprocess.run(
            cmd, input=png.tobytes(), capture_output=True, timeout=10, check=False
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return '', 0.0
    for line in reversed(done.stdout.decode('utf-8', 'replace').splitlines()):
        cols = line.split('\t')
        if len(cols) == 12 and cols[0] == '5' and cols[11].strip():
            return cols[11].strip(), float(cols[10])
    return '', 0.0


def _read_digits_once(
    image: np.ndarray, disc: Disc, up_unit_deg: float, s: StickerSettings
) -> tuple[int | None, float, str]:
    """Return the two-digit year in the centre, its confidence and the reason when None."""
    r = s.rect_px
    axes = np.array(disc.axes).reshape(2, 2)
    # Rectify the disc to 2r x 2r with up at the top: unit disc -> canvas, then turn.
    turn = np.radians(up_unit_deg + 90.0)
    rot = np.array([[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]])
    # canvas point p (centred, px) -> unit disc point q = rot @ (p / r) -> image.
    lin = axes @ rot / r
    off = np.asarray(disc.centre) - lin @ np.array([r, r])
    warp = np.hstack([lin, off[:, None]]).astype(np.float32)
    canvas = cv2.warpAffine(
        image,
        warp,
        (2 * r, 2 * r),
        flags=cv2.INTER_LANCZOS4 | cv2.WARP_INVERSE_MAP,
        borderMode=cv2.BORDER_REPLICATE,
    )
    half = int(r * CENTRE_RATIO * 0.95)
    crop = canvas[r - half : r + half, r - half : r + half]
    white = crop.min(axis=2)
    _, binary = cv2.threshold(white, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    # Only the centre disc: the paper beyond it is as white as the digits.
    inside = np.zeros_like(binary)
    cv2.circle(inside, (half, half), int(r * CENTRE_RATIO * 0.92), 255, cv2.FILLED)
    binary = cv2.bitwise_and(binary, inside)
    text = cv2.bitwise_not(binary)
    ys, xs = np.nonzero(binary)
    if len(xs) < 20:
        return None, 0.0, 'no digits'
    text = text[max(ys.min() - 3, 0) : ys.max() + 4, max(xs.min() - 3, 0) : xs.max() + 4]
    if text.shape[0] < 6:
        return None, 0.0, 'no digits'
    scale = 60.0 / text.shape[0]
    text = cv2.resize(text, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    text = cv2.copyMakeBorder(text, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
    out, conf = _tesseract_digits(text, s.tesseract_lang)
    if len(out) != 2 or conf < s.digit_min_conf:
        return None, conf, f'digits "{out}" at {conf:.0f}'
    year = 2000 + int(out)
    if not s.min_year <= year <= s.max_year:
        return None, conf, f'year {year} outside range'
    return year, conf, ''


def _read_digits(
    image: np.ndarray, disc: Disc, up_unit_deg: float, s: StickerSettings
) -> tuple[int | None, float, str]:
    """Return the year the digits give when three turns of the crop agree, else None.

    The turns are the nominal up and `digit_turn_deg` either side: an 8 read as a 6 in one turn was
    right in the others (4 wrong of 1800 stickers 50 to 60 px across with one read, none with three
    that must agree).
    """
    reads = [
        _read_digits_once(image, disc, up_unit_deg + turn, s)
        for turn in (0.0, -s.digit_turn_deg, s.digit_turn_deg)
    ]
    years = {r[0] for r in reads}
    conf = min(r[1] for r in reads)
    if years == {None} or None in years:
        return None, conf, next((r[2] for r in reads if r[0] is None), '')
    if len(years) > 1:
        return None, conf, f'digits disagree {sorted(years)}'
    return reads[0][0], conf, ''


def _colour_year(disc: Disc, s: StickerSettings) -> int | None:
    """Return the year the ring colour names in the settings table, or None."""
    if not s.year_colours:
        return None
    hue = _hue_diff
    h = float(cv2.cvtColor(np.uint8([[disc.rgb[::-1]]]), cv2.COLOR_BGR2HSV)[0, 0, 0])
    close = [
        y
        for y, rgb in s.year_colours
        if hue(h, float(cv2.cvtColor(np.uint8([[rgb[::-1]]]), cv2.COLOR_BGR2HSV)[0, 0, 0]))
        <= s.colour_hue_tol
    ]
    return close[0] if len(close) == 1 else None


def read_disc(
    image_bgr: np.ndarray, disc: Disc, up_angle_rad: float, settings: StickerSettings | None = None
) -> StickerReading:
    """Read a disc's due month and year.

    The month is the punched sector's angle against `up_angle_rad`; it is refused when the angle
    lies within `up_uncertainty_deg` of a sector boundary, as the rail may lean. The year digits
    are read only on a disc at least `min_year_disc_px` across.

    Args:
        image_bgr: The frame, BGR.
        disc: A disc from `find_discs`.
        up_angle_rad: Direction of world up in the image, radians, `atan2(dy, dx)` with y down.
        settings: Thresholds; defaults when None.
    """
    s = settings or StickerSettings()
    out = StickerReading(disc=disc, month_reason='', year_reason='')
    axes = np.array(disc.axes).reshape(2, 2)
    rail = rail_up(image_bgr, disc, up_angle_rad, s)
    uncertainty = s.up_uncertainty_deg
    if rail is not None:
        out.rail_deg, up_angle_rad, uncertainty = (
            round(float(np.degrees(rail[0])), 1),
            rail[0],
            s.rail_uncertainty_deg,
        )
    up = np.linalg.solve(axes, np.array([np.cos(up_angle_rad), np.sin(up_angle_rad)]))
    up_unit = float(np.degrees(np.arctan2(up[1], up[0])))
    gap, out.gap_depth, reason = _gap_angle(image_bgr, disc, s)
    if gap is None:
        out.month_reason = reason
    else:
        out.gap_deg = float((gap - up_unit) % 360)
        sector = round(out.gap_deg / SECTOR_DEG)
        offset = out.gap_deg - sector * SECTOR_DEG
        if abs(offset) > SECTOR_DEG / 2 - uncertainty:
            out.month_reason = f'gap {offset:+.0f} deg off a sector centre'
        else:
            out.month = sector % 12 or 12
    out.year_colour = _colour_year(disc, s)
    if 2 * disc.radius_px < s.min_year_disc_px:
        out.year_reason = 'disc too small for the digits'
    else:
        out.year_digits, out.digit_conf, out.year_reason = _read_digits(image_bgr, disc, up_unit, s)
    return out


def read_sticker(
    image_bgr: np.ndarray,
    roi: tuple[int, int, int, int] | None = None,
    up_px: tuple[float, float] | None = None,
    settings: StickerSettings | None = None,
) -> StickerReading:
    """Return the reading of the best disc in an image; `disc` None when there is none.

    Args:
        image_bgr: The frame, BGR.
        roi: Search region (x0, y0, x1, y1), px.
        up_px: World up in the image as a vector (x, y), px; straight up the image when None.
        settings: Thresholds.
    """
    s = settings or StickerSettings()
    discs = find_discs(image_bgr, roi, s)
    if not discs:
        return StickerReading()
    ux, uy = up_px if up_px is not None else (0.0, -1.0)
    return read_disc(image_bgr, discs[0], float(np.arctan2(uy, ux)), s)


def frame_geometry(
    frame: dict, index: dict, margin_px: int = 20
) -> tuple[tuple[int, int, int, int] | None, tuple[float, float] | None]:
    """Return where to look for the sticker and which way is up, from an evidence frame.

    Args:
        frame: A frame entry of the folder's `index.json` (intrinsics, camera_pose_map).
        index: The folder's `index.json` (the ladder's `pose` x, y, z, yaw and `size` L, W, H).
        margin_px: Margin added around the projected box.

    Returns:
        The search region (x0, y0, x1, y1), None when the box is not fully in front of the
        camera, and the up vector (x, y) in the image, None when it cannot be projected.
    """
    try:
        k = frame['intrinsics']
        cam = np.array(frame['camera_pose_map'], dtype=float)
        x, y, z, yaw = (float(v) for v in index['pose'][:4])
        length, width, height = (float(v) for v in index['size'][:3])
    except (KeyError, TypeError, ValueError):
        return None, None
    inv = np.linalg.inv(cam)

    def project(points: np.ndarray) -> np.ndarray | None:
        cam_pts = (inv[:3, :3] @ points.T).T + inv[:3, 3]
        if np.any(cam_pts[:, 2] < 0.05):
            return None
        return np.stack(
            [
                k['fx'] * cam_pts[:, 0] / cam_pts[:, 2] + k['cx'],
                k['fy'] * cam_pts[:, 1] / cam_pts[:, 2] + k['cy'],
            ],
            axis=1,
        )

    c, sn = np.cos(yaw), np.sin(yaw)
    corners = np.array(
        [
            [sx * length / 2, sy * width / 2, sz * height / 2]
            for sx in (-1, 1)
            for sy in (-1, 1)
            for sz in (-1, 1)
        ]
    )
    world = corners @ np.array([[c, sn, 0], [-sn, c, 0], [0, 0, 1]]) + [x, y, z]
    pix = project(world)
    roi = None
    if pix is not None:
        lo, hi = pix.min(axis=0) - margin_px, pix.max(axis=0) + margin_px
        roi = (int(lo[0]), int(lo[1]), int(np.ceil(hi[0])), int(np.ceil(hi[1])))
    ends = project(np.array([[x, y, z], [x, y, z + 0.3]]))
    up = None
    if ends is not None and np.linalg.norm(ends[1] - ends[0]) > 1e-6:
        v = ends[1] - ends[0]
        up = (float(v[0] / np.linalg.norm(v)), float(v[1] / np.linalg.norm(v)))
    return roi, up


def aggregate(readings: list[tuple[str, StickerReading]]) -> dict[str, FieldValue]:
    """Combine a ladder's frames into the fields `due_month`, `due_year` and `next_due`.

    The month is confirmed when two frames agree and none ties it, single when one frame read it,
    a conflict when the frames' months tie. The year votes come from the digits (per frame) and the
    colour: confirmed when digits and colour agree or two frames' digits agree, a conflict when
    the sources disagree. `next_due` ("MM/YYYY") appears only from a month and a year that are not
    in conflict.

    Args:
        readings: (frame id, reading) for every frame with a disc.
    """

    def vote(votes: dict[int, list[str]]) -> tuple[int | None, bool, list[int]]:
        ranked = sorted(votes.items(), key=lambda kv: (-len(kv[1]), kv[0]))
        if not ranked:
            return None, False, []
        tied = len(ranked) > 1 and len(ranked[0][1]) == len(ranked[1][1])
        return ranked[0][0], tied, [v for v, _ in ranked[1:]]

    months: dict[int, list[str]] = {}
    digits: dict[int, list[str]] = {}
    colours: dict[int, list[str]] = {}
    for frame, r in readings:
        for table, value in ((months, r.month), (digits, r.year_digits), (colours, r.year_colour)):
            if value is not None:
                table.setdefault(value, []).append(frame)
    out: dict[str, FieldValue] = {}
    month_val: int | None = None
    month_status = ''
    if months:
        top, tied, others = vote(months)
        if tied:
            out['due_month'] = FieldValue(
                value=' / '.join(str(m) for m in sorted(months)),
                status='conflict',
                sources=['sticker-gap'],
                evidence=sorted({f for v in months.values() for f in v}),
            )
        else:
            month_val = top
            month_status = 'confirmed' if len(months[top]) >= 2 else 'single'
            out['due_month'] = FieldValue(
                value=str(top),
                status=month_status,
                sources=['sticker-gap'],
                evidence=months[top],
                others=[str(o) for o in others],
            )
    year_val: int | None = None
    year_status = ''
    d_top, d_tied, d_others = vote(digits)
    c_top, c_tied, c_others = vote(colours)
    if digits or colours:
        sources: list[str] = []
        evidence: list[str] = []
        conflict = d_tied or c_tied or (d_top is not None and c_top is not None and d_top != c_top)
        if d_top is not None and not d_tied:
            sources.append('sticker-digits')
            evidence += digits[d_top]
        if c_top is not None and not c_tied:
            sources.append('sticker-colour')
            evidence += [f for f in colours[c_top] if f not in evidence]
        if conflict:
            values = sorted({*digits, *colours})
            out['due_year'] = FieldValue(
                value=' / '.join(str(v) for v in values),
                status='conflict',
                sources=['sticker-digits'] * bool(digits) + ['sticker-colour'] * bool(colours),
                evidence=sorted({f for t in (digits, colours) for v in t.values() for f in v}),
            )
        else:
            year_val = d_top if d_top is not None else c_top
            digit_frames = len(digits.get(year_val, []))
            agreed = 'sticker-digits' in sources and 'sticker-colour' in sources
            year_status = 'confirmed' if agreed or digit_frames >= 2 else 'single'
            out['due_year'] = FieldValue(
                value=str(year_val),
                status=year_status,
                sources=sources,
                evidence=evidence,
                others=[str(o) for o in d_others + c_others],
            )
    if month_val is not None and year_val is not None:
        status = 'confirmed' if month_status == year_status == 'confirmed' else 'single'
        out['next_due'] = FieldValue(
            value=f'{month_val:02d}/{year_val}',
            status=status,
            sources=sorted({*out['due_month'].sources, *out['due_year'].sources}),
            evidence=sorted({*out['due_month'].evidence, *out['due_year'].evidence}),
        )
    return out
