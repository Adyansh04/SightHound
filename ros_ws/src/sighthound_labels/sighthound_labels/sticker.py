"""The inspection sticker's due date, read geometrically from small round discs in photos.

A sticker ("Pruefplakette", 40 mm across) is a ring of months 1 to 12 around a centre that holds
the 2-digit year; the due month's sector is punched out, so the rail shows through. In an
evidence frame it is 20 to 60 px across: the month numbers cannot be read, but the punched sector
can be found. `find_discs` finds candidate discs, `read_disc` takes the month from the gap's angle
against the image of "up" and the year from the centre digits (large discs only) and the ring
colour, and `aggregate` combines a ladder's frames. Only the year digits call Tesseract; the rest
is pure and needs no ROS. A value that is not clear is not returned: a missing month is better
than a wrong one.

This module is the entry point; the parts live in the `sticker_*` modules.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any

import numpy as np

from sighthound_labels.sticker_aggregate import aggregate
from sighthound_labels.sticker_discs import Disc, find_discs
from sighthound_labels.sticker_geometry import frame_geometry
from sighthound_labels.sticker_month import gap_angle, rail_up
from sighthound_labels.sticker_settings import SECTOR_DEG, StickerSettings
from sighthound_labels.sticker_year import colour_year, read_digits
from sighthound_labels.tesseract import TesseractError

__all__ = [
    'Disc',
    'StickerReading',
    'StickerSettings',
    'aggregate',
    'find_discs',
    'frame_geometry',
    'rail_up',
    'read_disc',
    'read_sticker',
]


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
        engine_error: Why Tesseract could not read the digits, when it could not run.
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
    engine_error: str | None = None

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


def read_disc(
    image_bgr: np.ndarray,
    disc: Disc,
    up_angle_rad: float,
    settings: StickerSettings | None = None,
    lying: bool = False,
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
        lying: The ladder lies: world up says nothing of the sticker's up, and the rail's two
            directions cannot be told apart, so only the year colour is read.
    """
    s = settings or StickerSettings()
    out = StickerReading(disc=disc, month_reason='', year_reason='')
    if lying:
        out.month_reason = out.year_reason = 'ladder lies'
        out.year_colour = colour_year(disc, s)
        return out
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
    gap, out.gap_depth, reason = gap_angle(image_bgr, disc, s)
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
    out.year_colour = colour_year(disc, s)
    if 2 * disc.radius_px < s.min_year_disc_px:
        out.year_reason = 'disc too small for the digits'
    else:
        try:
            out.year_digits, out.digit_conf, out.year_reason = read_digits(
                image_bgr, disc, up_unit, s
            )
        except TesseractError as error:
            out.year_reason = 'tesseract unavailable'
            out.engine_error = str(error)
    return out


def read_sticker(
    image_bgr: np.ndarray,
    roi: tuple[int, int, int, int] | None = None,
    up_px: tuple[float, float] | None = None,
    settings: StickerSettings | None = None,
    lying: bool = False,
) -> StickerReading:
    """Return the reading of the best disc in an image; `disc` None when there is none.

    Args:
        image_bgr: The frame, BGR.
        roi: Search region (x0, y0, x1, y1), px.
        up_px: World up in the image as a vector (x, y), px; straight up the image when None.
        settings: Thresholds.
        lying: The ladder lies; see `read_disc`.
    """
    s = settings or StickerSettings()
    discs = find_discs(image_bgr, roi, s)
    if not discs:
        return StickerReading()
    ux, uy = up_px if up_px is not None else (0.0, -1.0)
    return read_disc(image_bgr, discs[0], float(np.arctan2(uy, ux)), s, lying)
