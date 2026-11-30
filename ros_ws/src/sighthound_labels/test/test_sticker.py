"""The sticker reader on synthetic stickers: diameters 20 to 140 px, turned, squashed, blurred,
noisy and JPEG-compressed. The geometry is the drawing's (400 px: outer ring 200 to 166, month
band to 90, centre below), copied here so the test does not depend on the simulator."""

from __future__ import annotations

import functools
import importlib
import importlib.util
import shutil
import sys
from dataclasses import replace
from unittest import mock

import cv2
import numpy as np
import pytest
from PIL import Image, ImageDraw, ImageFont
from sighthound_labels.fields import FieldValue
from sighthound_labels.sticker import (
    StickerReading,
    StickerSettings,
    aggregate,
    find_discs,
    frame_geometry,
    read_sticker,
)
from sighthound_labels.sticker_discs import hue_diff
from sighthound_labels.tesseract import TesseractError, read_words

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
COLOURS = {2026: (230, 120, 20), 2027: (40, 120, 200), 2028: (40, 150, 60)}
SETTINGS = StickerSettings.from_config(
    {'year_colours': [{'year': y, 'rgb': list(c)} for y, c in COLOURS.items()]}
)
DIAMETERS = (20, 28, 40, 60, 90, 140)
ROTATIONS = (-25, -10, 0, 12, 25)


def _font(size: int) -> ImageFont.ImageFont:
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default(size)


def sticker_rgba(month: int, year: int, size: int = 400) -> np.ndarray:
    """Return the sticker drawing, RGBA: ring, white month band, punched sector, centre year."""
    colour = COLOURS[year]
    image = Image.new('RGBA', (size, size), (0, 0, 0, 0))
    draw = ImageDraw.Draw(image)
    draw.ellipse([0, 0, size - 1, size - 1], fill=(*colour, 255))
    draw.ellipse([34, 34, size - 35, size - 35], fill=(250, 250, 250, 255))
    for m in range(1, 13):
        angle = np.radians(m * 30 - 90)
        if m == month:
            draw.pieslice(
                [34, 34, size - 35, size - 35], m * 30 - 105, m * 30 - 75, fill=(0, 0, 0, 0)
            )
            continue
        draw.text(
            (200 + 120 * np.cos(angle), 200 + 120 * np.sin(angle)),
            str(m),
            fill='black',
            font=_font(36),
            anchor='mm',
        )
    draw.ellipse([110, 110, size - 111, size - 111], fill=(*colour, 255))
    draw.text((200, 200), str(year)[2:], fill='white', font=_font(110), anchor='mm')
    draw.text((200, 18), 'Naechste Pruefung', fill='white', font=_font(15), anchor='mt')
    return np.asarray(image)


def rail(height: int, width: int, rng: np.random.Generator, bar: int = 0) -> np.ndarray:
    """Return a brushed-metal rail background, BGR: a grey gradient with vertical streaks.

    With `bar` > 0 the rail is a bar of that width in px with dark edges, on a darker ground.
    """
    base = np.linspace(rng.uniform(110, 140), rng.uniform(150, 185), width)
    streaks = np.repeat(rng.normal(0, 6, width)[None, :], height, axis=0)
    grey = np.clip(base[None, :] + streaks, 0, 255)
    if bar:
        x = np.abs(np.arange(width) - width / 2)
        grey = np.where(x[None, :] < bar / 2, grey, 70.0)
        grey = np.where(np.abs(x[None, :] - bar / 2) < max(bar / 40, 1.0), 30.0, grey)
    return np.repeat(grey[..., None], 3, axis=2) + np.array([8, 3, 0])


def render(
    diameter: int,
    month: int,
    year: int,
    rot_deg: float,
    squash_deg: float = 0.0,
    seed: int = 0,
    jpeg: int = 75,
    bar: float = 0.75,
) -> tuple[np.ndarray, tuple[float, float]]:
    """Return a frame with the sticker pasted on a rail and the image direction of world up.

    The sticker is turned `rot_deg` clockwise, squashed along x as seen from `squash_deg` off its
    normal, blurred, noised and JPEG-compressed at quality `jpeg`.
    """
    rng = np.random.default_rng(seed)
    up_scale, canvas = 4, int(diameter * 2.4)
    big = canvas * up_scale
    sticker = cv2.resize(
        sticker_rgba(month, year), (diameter * up_scale,) * 2, interpolation=cv2.INTER_AREA
    ).astype(np.float32)
    turn = np.radians(rot_deg)
    rotation = np.array([[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]])
    lin = np.diag([np.cos(np.radians(squash_deg)), 1.0]) @ rotation
    half = np.array([diameter * up_scale / 2] * 2)
    matrix = np.hstack([lin, (np.array([big / 2] * 2) - lin @ half)[:, None]])
    warped = cv2.warpAffine(sticker, matrix, (big, big), flags=cv2.INTER_LINEAR)
    alpha = warped[..., 3:] / 255.0
    # The sticker is stuck along its rail: the rail is turned and squashed with it.
    back = rail(big, big, rng, bar=int(big * bar))
    back = cv2.warpAffine(
        back.astype(np.float32),
        matrix,
        (big, big),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REPLICATE,
    )
    frame = back * (1 - alpha) + warped[..., 2::-1] * alpha
    frame = cv2.resize(frame, (canvas, canvas), interpolation=cv2.INTER_AREA)
    frame = cv2.GaussianBlur(frame, (0, 0), 0.6 + diameter / 120)
    frame = np.clip(frame + rng.normal(0, 3.0, frame.shape), 0, 255).astype(np.uint8)
    ok, enc = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, jpeg])
    assert ok
    up = lin @ np.array([0.0, -1.0])
    return cv2.imdecode(enc, cv2.IMREAD_COLOR), tuple(float(v) for v in up / np.linalg.norm(up))


def grid_cases():
    """Yield (diameter, month, year, rotation, squash, seed) over the grid."""
    rng = np.random.default_rng(7)
    for d in DIAMETERS:
        for i, rot in enumerate(ROTATIONS):
            for k in range(2):
                yield (
                    d,
                    int(rng.integers(1, 13)),
                    int(rng.choice(list(COLOURS))),
                    rot,
                    30.0 if (i + k) % 2 else 0.0,
                    int(rng.integers(1 << 30)),
                )


@functools.lru_cache(maxsize=1)
def run_grid(settings: StickerSettings = SETTINGS) -> list[tuple]:
    """Return (case, reading) for every grid case; up is the true one, off by up to 6 degrees."""
    rng = np.random.default_rng(3)
    out = []
    for case in grid_cases():
        d, month, year, rot, squash, seed = case
        frame, up = render(d, month, year, rot, squash, seed)
        lean = np.radians(rng.uniform(-6, 6))
        c, s = np.cos(lean), np.sin(lean)
        up = (c * up[0] - s * up[1], s * up[0] + c * up[1])
        out.append((case, read_sticker(frame, None, up, settings)))
    return out


def test_the_grid_has_no_wrong_month_or_year():
    results = run_grid()
    wrong = [
        (c, r.month, r.year_digits, r.year_colour)
        for c, r in results
        if r.month not in (None, c[1])
        or r.year_digits not in (None, c[2])
        or r.year_colour not in (None, c[2])
    ]
    assert not wrong
    months = sum(r.month is not None for _, r in results)
    assert months >= len(results) * 0.25


@pytest.mark.skipif(shutil.which('tesseract') is None, reason='needs Tesseract')
def test_large_stickers_give_their_year_from_the_digits():
    big = [(c, r) for c, r in run_grid() if c[0] >= 60]
    assert sum(r.year_digits == c[2] for c, r in big) >= len(big) * 0.8


def test_a_disc_is_found_where_it_was_pasted_and_not_on_a_bare_rail():
    frame, _ = render(60, 5, 2027, 0)
    (disc,) = find_discs(frame)
    assert abs(disc.centre[0] - frame.shape[1] / 2) < 3
    assert abs(disc.radius_px - 30) < 5
    assert not find_discs(rail(100, 100, np.random.default_rng(0)).astype(np.uint8))


def test_a_gap_near_a_sector_boundary_gives_no_month():
    # Rail edges would give the true direction: switch them off to test the projected up alone.
    plain = replace(SETTINGS, min_rail_strength=2.0)
    frame, up = render(90, 3, 2027, 15)
    assert read_sticker(frame, None, (0.0, -1.0), plain).month is None
    assert read_sticker(frame, None, up, plain).month == 3
    assert read_sticker(frame, None, (0.0, -1.0), SETTINGS).month == 3


def test_no_year_colour_table_means_no_year_from_colour():
    frame, up = render(28, 3, 2027, 0)
    assert read_sticker(frame, None, up, StickerSettings()).year_colour is None


def _reading(month=None, digits=None, colour=None) -> StickerReading:
    return StickerReading(month=month, year_digits=digits, year_colour=colour)


def test_two_frames_with_the_same_month_confirm_it():
    out = aggregate([('a', _reading(6)), ('b', _reading(6))])
    assert out['due_month'].status == 'confirmed'
    assert 'next_due' not in out


def test_one_frame_is_single_and_tied_frames_conflict():
    assert aggregate([('a', _reading(6))])['due_month'].status == 'single'
    out = aggregate([('a', _reading(6)), ('b', _reading(9))])
    assert out['due_month'].status == 'conflict'


def test_digits_and_colour_agreeing_confirm_the_year_and_give_next_due():
    out = aggregate([('a', _reading(6, 2027, 2027)), ('b', _reading(6))])
    assert out['due_year'].status == 'confirmed'
    assert out['next_due'].value == '06/2027'
    assert out['next_due'].status == 'confirmed'


def test_digits_against_colour_is_a_conflict_without_next_due():
    out = aggregate([('a', _reading(6, 2027, 2026)), ('b', _reading(6))])
    assert out['due_year'].status == 'conflict'
    assert 'next_due' not in out
    assert isinstance(out['due_year'], FieldValue)


def test_colour_alone_is_a_single_year_and_a_month_alone_gives_no_next_due():
    assert aggregate([('a', _reading(None, None, 2027))])['due_year'].status == 'single'
    assert 'next_due' not in aggregate([('a', _reading(4))])


def test_frame_geometry_projects_up_and_the_box():
    frame = {
        'box_px': [500.0, 100.0, 780.0, 620.0],
        'intrinsics': {'fx': 900.0, 'fy': 900.0, 'cx': 640.0, 'cy': 360.0},
        # Camera 3 m south of the ladder looking north: z forward = +y, x right = +x.
        'camera_pose_map': [[1, 0, 0, 0], [0, 0, 1, -3], [0, -1, 0, 1], [0, 0, 0, 1]],
    }
    roi, up = frame_geometry(frame, {'pose': [0, 0, 1, 0], 'size': [1.0, 0.6, 2.0]})
    assert up == pytest.approx((0.0, -1.0), abs=1e-6)
    assert roi == (480, 80, 800, 640)
    assert frame_geometry({}, {'pose': [0, 0, 1, 0]})[0] is None


def test_hue_diff_is_circular_and_works_on_arrays():
    hues = np.array([0.0, 10.0, 170.0, 90.0])
    assert hue_diff(hues, 175.0).tolist() == [5.0, 15.0, 5.0, 85.0]
    assert hue_diff(3.0, 178.0) == 5.0


def test_a_lying_ladder_gives_no_month_or_digits_but_keeps_the_colour():
    frame, up = render(90, 6, 2027, 25, seed=1)
    upright = read_sticker(frame, None, up, SETTINGS)
    assert upright.month == 6
    lying = read_sticker(frame, None, up, SETTINGS, lying=True)
    assert lying.month is None and lying.year_digits is None
    assert lying.month_reason == 'ladder lies'
    assert lying.year_colour == 2027


def test_tesseract_failures_are_raised_not_read_as_no_text(monkeypatch):
    import subprocess

    image = np.zeros((20, 40), np.uint8)

    def missing(*args, **kwargs):
        raise FileNotFoundError('tesseract')

    monkeypatch.setattr(subprocess, 'run', missing)
    with pytest.raises(TesseractError):
        read_words(image, 'eng')

    def failed(*args, **kwargs):
        return subprocess.CompletedProcess(args, 1, b'', b'no deu data')

    monkeypatch.setattr(subprocess, 'run', failed)
    with pytest.raises(TesseractError, match='no deu data'):
        read_words(image, 'deu')

    def malformed(*args, **kwargs):
        tsv = b'header\n' + b'\t'.join([b'5'] + [b'0'] * 9 + [b'x', b'ab']) + b'\n'
        return subprocess.CompletedProcess(args, 0, tsv, b'')

    monkeypatch.setattr(subprocess, 'run', malformed)
    assert read_words(image, 'eng') == []


def test_the_config_block_mirrors_the_defaults():
    import dataclasses
    from pathlib import Path

    import yaml

    cfg = yaml.safe_load((Path(__file__).parents[1] / 'config' / 'labels.yaml').read_text())
    block = cfg['label_reader']['sticker']
    assert StickerSettings.from_config(block) == replace(
        StickerSettings(), year_colours=StickerSettings.from_config(block).year_colours
    )
    assert {f.name for f in dataclasses.fields(StickerSettings)} == set(block)


@pytest.fixture
def reader(monkeypatch):
    """The reader module, with stand-ins for the OCR and barcode libraries when not installed."""
    for name in ('rapidocr', 'zxingcpp'):
        if importlib.util.find_spec(name) is None:
            monkeypatch.setitem(sys.modules, name, mock.MagicMock())
    monkeypatch.delitem(sys.modules, 'sighthound_labels.reader', raising=False)
    return importlib.import_module('sighthound_labels.reader')


def test_read_object_writes_next_due_and_its_log(tmp_path, reader):
    import json

    class Engines:
        cfg = {'sticker': {}}
        sticker = SETTINGS
        unavailable: dict = {}

        def mark_unavailable(self, engine, error):
            self.unavailable[engine] = str(error)

        def read(self, image, frame, box_px=None):
            return [], [], []

    frames = []
    for i, month in enumerate((6, 6)):
        image, _ = render(90, month, 2027, 0, seed=i)
        cv2.imwrite(str(tmp_path / f'{i:03d}.jpg'), image)
        height, width = image.shape[:2]
        frames.append(
            {
                'id': f'L1-{i:03d}',
                'file': f'{i:03d}.jpg',
                'box_px': [0.0, 0.0, float(width), float(height)],
            }
        )
    frames.append({'id': 'L1-009', 'file': '000.jpg'})
    (tmp_path / 'index.json').write_text(json.dumps({'frames': frames}))
    fields = reader.read_object(tmp_path, tmp_path / 'verdict.json', Engines())
    assert fields['next_due']['value'] == '06/2027'
    assert fields['due_month']['status'] == 'confirmed'
    log = json.loads((tmp_path / 'label_log.json').read_text())
    assert log['sticker']['L1-000']['disc']['radius_px'] > 30
    # A frame with no box for the ladder is not searched: the disc in it may be another's.
    assert log['sticker']['L1-009'] == {'reason': 'ladder not in view'}
    assert not list(tmp_path.glob('*.partial'))

    (tmp_path / 'index.json').write_text(json.dumps({'frames': frames[:2], 'flags': ['lying']}))
    fields = reader.read_object(tmp_path, tmp_path / 'verdict.json', Engines())
    assert 'due_month' not in fields


def test_text_and_barcodes_outside_the_ladders_box_are_not_counted(monkeypatch, reader):
    class Result:
        boxes = [
            np.array([[100, 100], [220, 100], [220, 140], [100, 140]]),
            np.array([[900, 100], [1020, 100], [1020, 140], [900, 140]]),
        ]
        txts = ['Serien-Nr. 105502', 'Serien-Nr. 777']
        scores = [0.9, 0.9]

    class Corner:
        def __init__(self, x, y):
            self.x, self.y = x, y

    class Code:
        def __init__(self, text, x):
            self.text, self.valid = text, True
            self.position = type(
                'P', (), {'top_left': Corner(x, 50), 'bottom_right': Corner(x + 40, 90)}
            )()

    monkeypatch.setattr(
        reader.zxingcpp, 'read_barcodes', lambda image: [Code('4006381333931', 120), Code('x', 950)]
    )
    monkeypatch.setattr(reader, 'read_upright', lambda crop, lang: 'tess')
    engines = reader.Engines.__new__(reader.Engines)
    engines.cfg = {
        'box_margin': 0.15,
        'min_text_px': 20.0,
        'min_score': 0.6,
        'upscale': 1.0,
        'clahe_clip': 2.0,
        'tesseract_lang': 'deu',
    }
    engines.unavailable = {}
    engines.rapid = lambda image: Result()
    image = np.full((300, 1200, 3), 255, np.uint8)
    readings, barcodes, log = engines.read(image, 'L1-001', [50.0, 50.0, 300.0, 200.0])
    assert [e['counted'] for e in log] == [True, False]
    assert [e['on_ladder'] for e in log] == [True, False]
    assert readings[0].lines == ('Serien-Nr. 105502',)
    assert barcodes == [('4006381333931', 'L1-001')]


def test_a_missing_tesseract_is_recorded_once(reader):
    engines = reader.Engines.__new__(reader.Engines)
    engines.unavailable = {}
    engines.mark_unavailable('tesseract', TesseractError('no binary'))
    engines.mark_unavailable('tesseract', TesseractError('no binary'))
    assert engines.unavailable == {'tesseract': 'no binary'}
