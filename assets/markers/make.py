"""Draws every ladder's inspection label as a texture, in each marker type and label state.

One PNG per ladder id, marker (qr, apriltag, aruco, none) and state (valid, expired, dirty) in
``data/assets/labels/<id>_<marker>_<state>.png``; world.py binds the one a world file names, so a
marker or state is swapped in YAML. The label is our own design after German inspection
plaques (DGUV Information 208-016): ladder ID, "Nächste Prüfung" month and year, a year-colour
disc, and the machine-readable code. The QR code carries the ladder ID and next-inspection date;
AprilTag (tag36h11) and ArUco (DICT_6X6_250) ids index the ladder list. Uses OpenCV and Pillow
(Isaac Sim's Python has both); Python because it is asset generation.

    /isaac-sim/python.sh assets/markers/make.py data/assets/labels
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

#: 10 px per mm: the label is 60 x 90 mm.
WIDTH_PX, HEIGHT_PX = 600, 900
CODE_PX = 400
#: Next-inspection dates (the hackathon is in November 2026).
DATES = {'valid': '06/2027', 'expired': '09/2026', 'dirty': '06/2027'}
#: Year disc colours (vendors' common cycle; no official table exists).
YEAR_COLOURS = {'2026': (230, 120, 20), '2027': (40, 120, 200)}
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def font(size: int) -> ImageFont.ImageFont:
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default(size)


def text(words: str) -> str:
    """Return the words as the font can draw them: umlauts spelled out without DejaVu."""
    if Path(FONT).is_file():
        return words
    return words.replace('Ü', 'UE').replace('ä', 'ae').replace('ü', 'ue')


def code_image(marker: str, ladder_id: str, index: int, date: str) -> Image.Image | None:
    """Return the machine-readable code, CODE_PX square, or None for no code."""
    if marker == 'qr':
        payload = json.dumps({'id': ladder_id, 'next_inspection': date}, separators=(',', ':'))
        encoder = cv2.QRCodeEncoder.create()
        qr = encoder.encode(payload)
        # Whole pixels per module (uneven modules defeat decoders), padded white to CODE_PX.
        scale = CODE_PX // qr.shape[0]
        qr = cv2.resize(qr, (qr.shape[1] * scale, qr.shape[0] * scale),
                        interpolation=cv2.INTER_NEAREST)
        pad = CODE_PX - qr.shape[0]
        image = cv2.copyMakeBorder(qr, pad // 2, pad - pad // 2, pad // 2, pad - pad // 2,
                                   cv2.BORDER_CONSTANT, value=255)
    elif marker in ('apriltag', 'aruco'):
        family = cv2.aruco.DICT_APRILTAG_36h11 if marker == 'apriltag' else cv2.aruco.DICT_6X6_250
        dictionary = cv2.aruco.getPredefinedDictionary(family)
        image = cv2.aruco.generateImageMarker(dictionary, index, CODE_PX)
    else:
        return None
    return Image.fromarray(image).convert('RGB')


def label(ladder_id: str, index: int, marker: str, state: str) -> Image.Image:
    """Return one label texture."""
    date = DATES[state]
    image = Image.new('RGB', (WIDTH_PX, HEIGHT_PX), (245, 245, 240))
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 0, WIDTH_PX, 110], fill=(20, 60, 140))
    draw.text((30, 22), text('GEPRÜFT'), fill='white', font=font(58))
    draw.text((30, 125), f'Leiter {ladder_id}', fill=(20, 20, 20), font=font(52))
    draw.text((30, 195), text('Nächste Prüfung:'), fill=(20, 20, 20), font=font(36))
    draw.text((30, 240), date, fill=(180, 20, 20) if state == 'expired' else (20, 20, 20),
              font=font(64))
    year = date.split('/')[1]
    disc = YEAR_COLOURS.get(year, (120, 120, 120))
    draw.ellipse([430, 140, 570, 280], fill=disc, outline=(20, 20, 20), width=4)
    draw.text((452, 185), year[2:], fill='white', font=font(56))
    code = code_image(marker, ladder_id, index, date)
    if code is not None:
        image.paste(code, ((WIDTH_PX - CODE_PX) // 2, 350))
    draw.text((30, 820), 'DGUV I 208-016', fill=(90, 90, 90), font=font(28))
    if state == 'dirty':
        rng = np.random.default_rng(index)
        pixels = np.asarray(image).astype(float)
        mud = np.zeros(pixels.shape[:2])
        yy, xx = np.mgrid[0:HEIGHT_PX, 0:WIDTH_PX]
        # Splashes over three corners of the code (a tag's border, a QR code's finder patterns)
        # and its centre (more data than error correction recovers), and over the date, so the
        # label is unreadable by machine and by eye; then random ones.
        code_x, code_y = (WIDTH_PX - CODE_PX) // 2, 350
        splashes = [(code_x + (0.15 + 0.7 * u) * CODE_PX, code_y + (0.15 + 0.7 * v) * CODE_PX,
                     rng.uniform(0.35, 0.45) * CODE_PX) for u, v in ((0, 0), (1, 0), (0, 1))]
        splashes.append((code_x + 0.5 * CODE_PX, code_y + 0.5 * CODE_PX, 0.4 * CODE_PX))
        splashes.append((rng.uniform(110, 250), rng.uniform(255, 290), rng.uniform(120, 150)))
        splashes += [(rng.uniform(0, WIDTH_PX), rng.uniform(150, HEIGHT_PX), rng.uniform(60, 170))
                     for _ in range(10)]
        for cx, cy, r in splashes:
            mud = np.maximum(mud, np.clip(1.0 - np.hypot(xx - cx, yy - cy) / r, 0, 1))
        # Fully opaque in the middle (adaptive thresholds read codes through 97 % mud), thinning out
        # at the edge.
        mud = np.clip(mud * 3.0, 0, 1.0)[..., None]
        pixels = pixels * (1 - mud) + np.array([95, 75, 50]) * mud
        image = Image.fromarray(pixels.astype(np.uint8))
    return image


def decode(image: Image.Image, marker: str) -> str | None:
    """Return what OpenCV reads from a label's code (the QR payload or the tag id), else None."""
    gray = cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2GRAY)
    if marker == 'qr':
        # OpenCV's two QR detectors; the classic one misses some valid codes.
        for detector in (cv2.QRCodeDetector(), cv2.QRCodeDetectorAruco()):
            payload, _, _ = detector.detectAndDecode(gray)
            if payload:
                return payload
        return None
    family = cv2.aruco.DICT_APRILTAG_36h11 if marker == 'apriltag' else cv2.aruco.DICT_6X6_250
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(family))
    _, found, _ = detector.detectMarkers(gray)
    return str(int(found[0][0])) if found is not None and len(found) else None


def ladder_ids(worlds: Path) -> list[str]:
    """Return every ladder id of every world file, in a fixed order."""
    ids = []
    for path in sorted(worlds.glob('*.yaml')):
        ids += [ladder['id'] for ladder in yaml.safe_load(path.read_text()).get('ladders', [])]
    return ids


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/assets/labels')
    out.mkdir(parents=True, exist_ok=True)
    ids = ladder_ids(Path(__file__).resolve().parents[2] / 'sim/config/worlds')
    unreadable, readable_dirty = [], []
    for index, ladder_id in enumerate(ids):
        for marker in ('qr', 'apriltag', 'aruco', 'none'):
            for state in DATES:
                image = label(ladder_id, index, marker, state)
                image.save(out / f'{ladder_id}_{marker}_{state}.png')
                if marker == 'none':
                    continue
                # Clean codes must read back exactly; dirty ones are meant to be unreadable.
                read = decode(image, marker)
                want = (str(index) if marker != 'qr' else json.dumps(
                    {'id': ladder_id, 'next_inspection': DATES[state]}, separators=(',', ':')))
                if state != 'dirty' and read != want:
                    unreadable.append(f'{ladder_id}_{marker}_{state}')
                if state == 'dirty' and read is not None:
                    readable_dirty.append(f'{ladder_id}_{marker}')
    # The index each AprilTag and ArUco id stands for.
    (out / 'marker_ids.json').write_text(json.dumps(dict(enumerate(ids)), indent=1))
    print(f'Wrote {len(ids) * 12} labels for {len(ids)} ladders to {out}')
    print(f'Dirty labels OpenCV still reads: {len(readable_dirty)} {readable_dirty}')
    if unreadable:
        sys.exit(f'Labels whose code does not read back: {unreadable}')


if __name__ == '__main__':
    main()
