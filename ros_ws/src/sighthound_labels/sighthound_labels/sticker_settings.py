"""The inspection sticker's drawing constants and the thresholds of its reader."""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any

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
    size_scale_min: float = 0.8
    size_scale_max: float = 2.3
    size_scale_step: float = 0.05
    roi_margin_px: int = 20
    up_probe_m: float = 0.3
    near_plane_m: float = 0.05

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
