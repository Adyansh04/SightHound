"""The sticker's year: digits in the centre, read by Tesseract, and the ring colour."""

from __future__ import annotations

import cv2
import numpy as np

from sighthound_labels.sticker_discs import Disc, hue_diff
from sighthound_labels.sticker_settings import CENTRE_RATIO, StickerSettings
from sighthound_labels.tesseract import read_words


def _read_two_digits(gray: np.ndarray, lang: str) -> tuple[str, float]:
    """Return the digits Tesseract reads in one line and its confidence, 0 to 100."""
    # --psm 7 (one line) read 15 of 15 two-digit crops at 60 px where --psm 8 read 6.
    words = read_words(gray, lang, whitelist='0123456789')
    return words[-1] if words else ('', 0.0)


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
    out, conf = _read_two_digits(text, s.tesseract_lang)
    if len(out) != 2 or conf < s.digit_min_conf:
        return None, conf, f'digits "{out}" at {conf:.0f}'
    year = 2000 + int(out)
    if not s.min_year <= year <= s.max_year:
        return None, conf, f'year {year} outside range'
    return year, conf, ''


def read_digits(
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


def colour_year(disc: Disc, s: StickerSettings) -> int | None:
    """Return the year the ring colour names in the settings table, or None."""
    if not s.year_colours:
        return None
    h = float(cv2.cvtColor(np.uint8([[disc.rgb[::-1]]]), cv2.COLOR_BGR2HSV)[0, 0, 0])
    close = [
        y
        for y, rgb in s.year_colours
        if hue_diff(h, float(cv2.cvtColor(np.uint8([[rgb[::-1]]]), cv2.COLOR_BGR2HSV)[0, 0, 0]))
        <= s.colour_hue_tol
    ]
    return close[0] if len(close) == 1 else None
