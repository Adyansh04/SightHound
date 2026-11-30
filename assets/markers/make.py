"""Draws every ladder's inspection label as a texture, in each marker type and label state.

One PNG per ladder id, marker (qr, apriltag, aruco, none) and state (valid, expired, dirty) in
``data/assets/labels/<id>_<marker>_<state>.png``; world.py binds the one a world file names, so a
marker or state is swapped in YAML. The label is our own design after German inspection
plaques (DGUV Information 208-016): ladder ID, "Nächste Prüfung" month and year, a year-colour
disc, and the machine-readable code. The QR code carries the ladder ID and next-inspection date;
AprilTag (tag36h11) and ArUco (DICT_6X6_250) ids index the ladder list.

A ladder whose world entry has a ``plate`` also gets ``<id>_plate_<state>.png``: the labels the
venue's ladders carry instead of codes (nesseler's photos, data/nesseler-data): the maker's type
plate (euroline's white plate printed along the rail, or Layher's orange strip), a round
inspection sticker with the due month cut out, and the site's number written on the rail in red
marker, true to size and transparent between them. ``<id>_plate_<state>.json`` keeps the printed
lines, so a run's label reading is scored against what is printed. Every PNG is 10 px per mm:
world.py sizes the label to its texture. Uses OpenCV and Pillow (Isaac Sim's Python has both);
Python because it is asset generation.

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
#: Next-inspection dates (the stickers' months and years).
DATES = {'valid': '06/2027', 'expired': '09/2026', 'dirty': '06/2027'}
#: Year disc colours (vendors' common cycle; no official table exists).
YEAR_COLOURS = {'2026': (230, 120, 20), '2027': (40, 120, 200)}
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def font(size: int, face: str = '-Bold') -> ImageFont.ImageFont:
    """Return DejaVu Sans in a face (`-Bold`, `` (regular), `-BoldOblique`) at a size in px."""
    try:
        return ImageFont.truetype(FONT.replace('-Bold', face), size)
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
        qr = cv2.resize(
            qr, (qr.shape[1] * scale, qr.shape[0] * scale), interpolation=cv2.INTER_NEAREST
        )
        pad = CODE_PX - qr.shape[0]
        image = cv2.copyMakeBorder(
            qr, pad // 2, pad - pad // 2, pad // 2, pad - pad // 2, cv2.BORDER_CONSTANT, value=255
        )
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
    draw.text(
        (30, 240), date, fill=(180, 20, 20) if state == 'expired' else (20, 20, 20), font=font(64)
    )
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
        splashes = [
            (
                code_x + (0.15 + 0.7 * u) * CODE_PX,
                code_y + (0.15 + 0.7 * v) * CODE_PX,
                rng.uniform(0.35, 0.45) * CODE_PX,
            )
            for u, v in ((0, 0), (1, 0), (0, 1))
        ]
        splashes.append((code_x + 0.5 * CODE_PX, code_y + 0.5 * CODE_PX, 0.4 * CODE_PX))
        splashes.append((rng.uniform(110, 250), rng.uniform(255, 290), rng.uniform(120, 150)))
        splashes += [
            (rng.uniform(0, WIDTH_PX), rng.uniform(150, HEIGHT_PX), rng.uniform(60, 170))
            for _ in range(10)
        ]
        for cx, cy, r in splashes:
            mud = np.maximum(mud, np.clip(1.0 - np.hypot(xx - cx, yy - cy) / r, 0, 1))
        # Fully opaque in the middle (adaptive thresholds read codes through 97 % mud), thinning out
        # at the edge.
        mud = np.clip(mud * 3.0, 0, 1.0)[..., None]
        pixels = pixels * (1 - mud) + np.array([95, 75, 50]) * mud
        image = Image.fromarray(pixels.astype(np.uint8))
    return image


# ----------------------------------------------------------------------------- plates
#: The plate label with euroline's plate: 60 x 240 mm along the rail, 10 px per mm: the type
#: plate on top, the inspection sticker and the handwritten number below it. Layher's is 60 x
#: 192 mm: its number goes in the strip's field.
PLATE_W_PX, PLATE_H_PX = 600, 2400
#: EAN-13's left-hand digit codes (L); R is their complement, G the reverse of R.
_EAN_L = (
    '0001101',
    '0011001',
    '0010011',
    '0111101',
    '0100011',
    '0110001',
    '0101111',
    '0111011',
    '0110111',
    '0001011',
)
#: The parity of the six left digits, by the first digit.
_EAN_FIRST = (
    'LLLLLL',
    'LLGLGG',
    'LLGGLG',
    'LLGGGL',
    'LGLLGG',
    'LGGLLG',
    'LGGGLL',
    'LGLGLG',
    'LGLGGL',
    'LGGLGL',
)


def ean13_modules(digits: str) -> str:
    """Return an EAN-13's 95 modules ('1' a bar) for 13 digits with a valid check digit.

    Raises:
        ValueError: If ``digits`` is not 13 digits or its check digit is wrong.
    """
    if len(digits) != 13 or not digits.isdigit():
        raise ValueError(f'EAN-13 needs 13 digits, got {digits!r}')
    total = sum(int(d) * (3 if i % 2 else 1) for i, d in enumerate(digits[:12]))
    if (10 - total % 10) % 10 != int(digits[12]):
        raise ValueError(f'EAN-13 {digits} has a wrong check digit')
    r_codes = [c.translate(str.maketrans('01', '10')) for c in _EAN_L]
    left = ''.join(
        _EAN_L[int(d)] if parity == 'L' else r_codes[int(d)][::-1]
        for d, parity in zip(digits[1:7], _EAN_FIRST[int(digits[0])], strict=True)
    )
    right = ''.join(r_codes[int(d)] for d in digits[7:])
    return '101' + left + '01010' + right + '101'


def draw_ean13(
    draw: ImageDraw.ImageDraw,
    digits: str,
    x: int,
    y: int,
    module_px: int = 4,
    bar_px: int = 200,
    numbers: bool = True,
) -> None:
    """Draw an EAN-13 at (x, y), its digits under it unless ``numbers`` is False: 0.4 mm modules
    at 10 px per mm."""
    for i, bit in enumerate(ean13_modules(digits)):
        if bit == '1':
            guard = i < 3 or 45 <= i < 50 or i >= 92
            draw.rectangle(
                [
                    x + i * module_px,
                    y,
                    x + (i + 1) * module_px - 1,
                    y + bar_px + (20 if guard else 0),
                ],
                fill='black',
            )
    if not numbers:
        return
    small = font(26, '')
    draw.text((x - 22, y + bar_px + 2), digits[0], fill='black', font=small)
    for k, group in enumerate((digits[1:7], digits[7:])):
        draw.text(
            (x + (4 + 46 * k) * module_px, y + bar_px + 2),
            '  '.join(group),
            fill='black',
            font=small,
        )


def read_ean(image: Image.Image) -> str | None:
    """Return the EAN OpenCV reads on a label texture, or None (a self-check of the drawing)."""
    if not hasattr(cv2, 'barcode'):
        return None
    grey = cv2.cvtColor(np.asarray(image.convert('RGB')), cv2.COLOR_RGB2GRAY)
    detector = cv2.barcode.BarcodeDetector()
    # OpenCV's detector finds bars of about 2 px per module, not the texture's 4 (or a strip's 14).
    for scale in (0.5, 0.35, 1.0, 0.2, 0.15):
        small = cv2.resize(grey, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        ok, texts, _, _ = detector.detectAndDecodeWithType(small)
        found = next((t for t in texts if t), None) if ok else None
        if found:
            return found
    return None


def fitted(
    draw: ImageDraw.ImageDraw, words: str, size: int, width: int, face: str = ''
) -> ImageFont.ImageFont:
    """Return the font at `size` px, smaller if `words` would be wider than `width` px."""
    while size > 10 and draw.textlength(text(words), font=font(size, face)) > width:
        size -= 2
    return font(size, face)


def decimal(value: float, places: int = 2) -> str:
    """Return a number as German print writes it: a decimal comma."""
    return f'{value:.{places}f}'.replace('.', ',')


def euroline_plate(spec: dict) -> tuple[Image.Image, list[str]]:
    """Return euroline's white type plate, 140 x 55 mm, and its printed lines (ladder_05's); with
    another maker in ``spec``, the same plate under that maker's name. Unknown fields (article,
    height, weight, serial) are left off rather than made up."""
    maker = spec.get('maker', 'euroline')
    euroline = maker.lower() == 'euroline'
    image = Image.new('RGBA', (1400, 550), (250, 250, 248, 255))
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle([2, 2, 1397, 547], radius=30, outline=(170, 170, 170), width=4)
    draw.text(
        (40, 60), maker, fill=(0, 72, 140), font=fitted(draw, maker, 110, 360, '-BoldOblique')
    )
    if euroline:
        draw.text((44, 200), 'Der sichere Aufstieg', fill=(0, 72, 140), font=font(30, ''))
        draw.text((44, 480), 'www.euroline-leitern.de', fill=(60, 60, 60), font=font(22, ''))
    head = f'{spec["type"]} {spec["article"]}' if spec.get('article') else spec['type']
    lines = [
        head,
        f'{spec.get("steps_word", "Stufen")} {spec["steps"]}',
        f'max. Nutzlast {spec.get("load_kg", 150)} kg',
        f'Leiterlänge {decimal(spec["length_m"])} m',
    ]
    if spec.get('height_m'):
        lines.append(f'max. Standhöhe {decimal(spec["height_m"])} m')
    if spec.get('weight_kg'):
        lines.append(f'Gewicht {decimal(spec["weight_kg"], 1)} kg')
    if spec.get('serial'):
        lines.append(f'Serien-Nr. {spec["serial"]}')
    lines.append('Gefertigt nach DIN EN 131')
    draw.text(
        (440, 34), text(lines[0]), fill='black', font=fitted(draw, lines[0], 48, 920, '-Bold')
    )
    for k, line in enumerate(lines[1:-1]):
        draw.text((440, 112 + 52 * k), text(line), fill='black', font=font(36, ''))
    draw.text(
        (440, 112 + 52 * (len(lines) - 2) + 12),
        text(lines[-1]),
        fill=(110, 110, 110),
        font=font(28, ''),
    )
    if spec.get('ean'):
        draw_ean13(draw, str(spec['ean']), 950, 150)
        lines.append(str(spec['ean']))
    lines[1:1] = ['euroline', 'Der sichere Aufstieg'] if euroline else [maker]
    # Printed along the rail: it reads from bottom to top.
    return image.rotate(90, expand=True), lines


def layher_strip(
    spec: dict, due: str, number: str | None, seed: int
) -> tuple[Image.Image, list[str]]:
    """Return Layher's orange label strip, 56 x 150 mm, and its printed lines (ladder_01's and
    the universal inspection label's: type, norm, article band, table, month grid), the site's
    number written in its field."""
    orange, dark = (238, 118, 0, 255), (30, 30, 30, 255)
    image = Image.new('RGBA', (560, 1500), orange)
    draw = ImageDraw.Draw(image)
    draw.text((30, 20), 'Layher', fill=dark, font=fitted(draw, 'Layher', 170, 440, '-Bold'))
    draw.rectangle([480, 50, 530, 100], fill=dark)
    type_words = spec['type'].replace('-', ' ')
    lines = [
        'Layher',
        type_words,
        'Leiter entspricht der DIN EN 131',
        f'{spec["article"]} 1-teilig',
    ]
    draw.text(
        (30, 230), text(type_words), fill=dark, font=fitted(draw, type_words, 60, 500, '-Bold')
    )
    draw.text((30, 320), text(lines[2]), fill=dark, font=fitted(draw, lines[2], 34, 500))
    draw.rectangle([0, 390, 560, 470], fill=dark)
    draw.text((30, 402), lines[3], fill='white', font=fitted(draw, lines[3], 58, 500, '-Bold'))
    rungs = 'Sprossen' if 'sprossen' in type_words.lower() else 'Stufen'
    table = [
        (f'{rungs} Anzahl', str(spec['steps'])),
        ('Leiterlänge', f'{decimal(spec["length_m"])} m'),
        ('Gewicht', f'{decimal(spec.get("weight_kg", 8.0), 1)} kg'),
        ('max. Belastung', f'{spec.get("load_kg", 150)} kg'),
    ]
    for k, (name, value) in enumerate(table):
        y = 500 + 70 * k
        draw.rectangle([20, y, 540, y + 66], outline=dark, width=3)
        draw.line([360, y, 360, y + 66], fill=dark, width=3)
        draw.text((34, y + 14), text(name), fill=dark, font=font(34, ''))
        draw.text((376, y + 14), text(value), fill=dark, font=font(34, '-Bold'))
        lines.append(f'{name} {value}')
    month, year = (int(v) for v in due.split('/'))
    draw.text((30, 800), text('Nächste Prüfung'), fill=dark, font=font(40, '-Bold'))
    for m in range(1, 13):
        x, y = 30 + ((m - 1) % 6) * 84, 870 + ((m - 1) // 6) * 84
        draw.rectangle(
            [x, y, x + 76, y + 76], outline=dark, width=3, fill=dark if m == month else None
        )
        draw.text(
            (x + 14, y + 16), f'{m:02d}', fill='white' if m == month else dark, font=font(36, '')
        )
    for k, y4 in enumerate(range(year - 1, year + 3)):
        x = 30 + k * 126
        draw.rectangle(
            [x, 1060, x + 116, 1136], outline=dark, width=3, fill=dark if y4 == year else None
        )
        draw.text((x + 14, 1076), str(y4), fill='white' if y4 == year else dark, font=font(36, ''))
    draw.text((30, 1170), text('Interne Leiter-Kennzeichnung:'), fill=dark, font=font(28, ''))
    draw.rectangle([30, 1210, 530, 1420], fill=(250, 246, 235, 255), outline=dark, width=3)
    if number is not None:
        image.alpha_composite(handwritten(number, seed, 480, 200), (40, 1215))
    draw.text((30, 1440), 'www.layher.com', fill=dark, font=font(26, ''))
    return image, lines


def inspection_sticker(due: str) -> Image.Image:
    """Return the round inspection sticker, 40 mm across: months 1 to 12 around the year's
    colour, the year in the middle, the due month cut away."""
    month, year = due.split('/')
    size = 400
    image = Image.new('RGBA', (size, size), (0, 0, 0, 0))
    draw = ImageDraw.Draw(image)
    colour = YEAR_COLOURS.get(year, (120, 120, 120))
    draw.ellipse([0, 0, size - 1, size - 1], fill=(*colour, 255))
    draw.ellipse([34, 34, size - 35, size - 35], fill=(250, 250, 250, 255))
    centre = size / 2
    for m in range(1, 13):
        angle = np.radians(m * 30 - 90)
        x, y = centre + 120 * np.cos(angle), centre + 120 * np.sin(angle)
        if m == int(month):
            # The month is punched out: the rail shows through.
            draw.pieslice(
                [34, 34, size - 35, size - 35], m * 30 - 105, m * 30 - 75, fill=(0, 0, 0, 0)
            )
            continue
        draw.text((x, y), str(m), fill='black', font=font(36, '-Bold'), anchor='mm')
    draw.ellipse([110, 110, size - 111, size - 111], fill=(*colour, 255))
    draw.text((centre, centre), year[2:], fill='white', font=font(110, '-Bold'), anchor='mm')
    draw.text(
        (centre, 18), text('Nächste Prüfung'), fill='white', font=font(15, '-Bold'), anchor='mt'
    )
    return image


def handwritten(words: str, seed: int, width: int = PLATE_W_PX, height: int = 300) -> Image.Image:
    """Return words written with a red marker, up to 20 mm tall, on a transparent ground of
    width x height px."""
    rng = np.random.default_rng(seed)
    mask = np.zeros((height, width), np.uint8)
    scale, thickness = 3.6, 15
    (w, h), _ = cv2.getTextSize(words, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
    scale *= min(1.0, (width - 60) / w, (height - 80) / h)
    (w, h), _ = cv2.getTextSize(words, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
    cv2.putText(
        mask,
        words,
        ((width - w) // 2, height // 2 + h // 2),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        255,
        thickness,
        cv2.LINE_AA,
    )
    turn = cv2.getRotationMatrix2D((width / 2, height / 2), float(rng.uniform(-6, 6)), 1.0)
    mask = cv2.warpAffine(mask, turn, (width, height))
    rgba = np.zeros((height, width, 4), np.uint8)
    rgba[..., :3] = (190, 25, 30)
    rgba[..., 3] = mask
    return Image.fromarray(rgba, 'RGBA')


def plate_label(spec: dict, state: str, seed: int) -> tuple[Image.Image, list[str]]:
    """Return a ladder's plate label (type plate, inspection sticker, handwritten number) and
    every line printed or written on it."""
    due = DATES[state]
    number = f'Nr. {spec["number"]}' if spec.get('number') is not None else None
    if spec['maker'].lower() == 'layher':
        # The number goes in the strip's own field: between a rung ladder's rung holes there is
        # no room for it below the sticker.
        plate, lines = layher_strip(spec, due, number, seed)
        canvas = Image.new('RGBA', (PLATE_W_PX, plate.height + 420), (0, 0, 0, 0))
        canvas.alpha_composite(plate, (20, 0))
        canvas.alpha_composite(inspection_sticker(due), (100, plate.height + 10))
    else:
        plate, lines = euroline_plate(spec)
        canvas = Image.new('RGBA', (PLATE_W_PX, PLATE_H_PX), (0, 0, 0, 0))
        canvas.alpha_composite(plate, (25, 40))
        canvas.alpha_composite(inspection_sticker(due), (100, 1540))
        if number is not None:
            canvas.alpha_composite(handwritten(number, seed), (0, 1980))
    if number is not None:
        lines.append(number)
    if state == 'dirty':
        rng = np.random.default_rng(seed)
        pixels = np.asarray(canvas).astype(float)
        yy, xx = np.mgrid[0 : canvas.height, 0:PLATE_W_PX]
        mud = np.zeros(pixels.shape[:2])
        for _ in range(14):
            cx, cy, r = rng.uniform(0, PLATE_W_PX), rng.uniform(0, 1500), rng.uniform(80, 220)
            mud = np.maximum(mud, np.clip(1.0 - np.hypot(xx - cx, yy - cy) / r, 0, 1))
        mud = (np.clip(mud * 3.0, 0, 1.0) * (pixels[..., 3] > 0))[..., None]
        pixels[..., :3] = pixels[..., :3] * (1 - mud) + np.array([95, 75, 50]) * mud
        canvas = Image.fromarray(pixels.astype(np.uint8), 'RGBA')
    return canvas, lines


# ----------------------------------------------------------------------------- strips
#: The tag we print for the venue's ladders (tests/robot/tags/README.md): a strip along the front
#: of a step, whose face looks along the ladder's depth axis and so still faces sideways when the
#: ladder has fallen onto its side. 285 mm long (A4 landscape prints it whole); its height fits
#: the step's face.
STRIP_W_PX = 2850
#: EAN-13 modules of 1.6 mm (16 px): about 2 px each in the label view, 0.5 m from the D455
#: (643 px); zxing-cpp decodes the strip from 1.6 px a module (28 Nov 2026).
STRIP_MODULE_PX = 16


def ean13_for(number: int) -> str:
    """Return the EAN-13 of a ladder number: prefix 2 (numbers for internal use), check digit."""
    digits = f'{200000000000 + number:012d}'
    total = sum(int(d) * (3 if i % 2 else 1) for i, d in enumerate(digits))
    return digits + str((10 - total % 10) % 10)


def strip_label(spec: dict, state: str) -> tuple[Image.Image, list[str]]:
    """Return a ladder's strip tag, read left to right, and its printed lines: the inspection
    sticker, the site's number as nesseler writes it ("Nr. 1", about 20 mm tall: the label
    reader's 20 px at 0.6 m) and an EAN-13 of the number, at 10 px per mm."""
    due = DATES[state]
    height = int(spec['height_mm'] * 10)
    number = f'Nr. {spec["number"]}'
    ean = ean13_for(int(spec['number']))
    image = Image.new('RGBA', (STRIP_W_PX, height), (250, 250, 248, 255))
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 0, STRIP_W_PX - 1, height - 1], outline=(150, 150, 150, 255), width=3)
    # Number, sticker, barcode: the round sticker keeps the text's strokes away from the bars,
    # which zxing-cpp otherwise misreads now and then.
    sticker_px = height - 40
    ean_px = 95 * STRIP_MODULE_PX
    ean_left = STRIP_W_PX - 30 - 7 * STRIP_MODULE_PX - ean_px
    sticker_left = ean_left - 11 * STRIP_MODULE_PX - sticker_px
    image.alpha_composite(
        inspection_sticker(due).resize((sticker_px, sticker_px), Image.LANCZOS), (sticker_left, 20)
    )
    face = fitted(draw, number, int(height * 0.85), sticker_left - 40 - 40, '-Bold')
    draw.text((40, height // 2), text(number), fill=(190, 20, 20), font=face, anchor='lm')
    draw_ean13(
        draw, ean, ean_left, 25, module_px=STRIP_MODULE_PX, bar_px=height - 70, numbers=False
    )
    if state == 'dirty':
        rng = np.random.default_rng(int(spec['number']))
        pixels = np.asarray(image).astype(float)
        yy, xx = np.mgrid[0:height, 0:STRIP_W_PX]
        mud = np.zeros(pixels.shape[:2])
        for _ in range(10):
            cx, cy, r = rng.uniform(0, STRIP_W_PX), rng.uniform(0, height), rng.uniform(60, 200)
            mud = np.maximum(mud, np.clip(1.0 - np.hypot(xx - cx, yy - cy) / r, 0, 1))
        mud = np.clip(mud * 3.0, 0, 1.0)[..., None]
        pixels[..., :3] = pixels[..., :3] * (1 - mud) + np.array([95, 75, 50]) * mud
        image = Image.fromarray(pixels.astype(np.uint8), 'RGBA')
    return image, [number, ean, f'Nächste Prüfung {due}']


def type_plate(spec: dict) -> Image.Image:
    """Return a ladder's type plate alone, read left to right: Layher's orange strip for a Layher
    ladder, else the white plate under its maker's name."""
    if spec['maker'].lower() == 'layher':
        return layher_strip(spec, DATES['valid'], None, 0)[0]
    return euroline_plate(spec)[0].rotate(-90, expand=True)


def sheet_page(title: str) -> tuple[Image.Image, ImageDraw.ImageDraw]:
    """Return an A4 landscape page at 10 px per mm with a title and a 100 mm bar to check the
    print's scale."""
    page = Image.new('RGB', (2970, 2100), 'white')
    draw = ImageDraw.Draw(page)
    draw.text((85, 60), text(title), fill='black', font=font(46, '-Bold'))
    draw.rectangle([85, 150, 85 + 1000, 175], fill='black')
    for mm in range(0, 101, 10):
        draw.line([85 + mm * 10, 175, 85 + mm * 10, 200], fill='black', width=3)
    draw.text((85 + 1020, 150), '100 mm', fill='black', font=font(36, ''))
    return page, draw


def print_sheet(strips: list[tuple[str, dict]], plates: list[tuple[str, dict]], path: Path) -> None:
    """Write the real ladders' strips (page 1) and type plates (page 2) at true size to a PDF: A4
    landscape at 10 px per mm (254 dpi), cut outlines, a 100 mm bar to check the scale, and where
    each goes."""
    page, draw = sheet_page(
        'Sighthound ladder tags: print at 100 % (actual size), check the bar' ' is 100 mm'
    )
    y = 290
    for _ladder_id, spec in strips:
        image, _ = strip_label(spec, 'valid')
        draw.text(
            (85, y - 70),
            text(f'{spec["number"]}: {spec["where"]}'),
            fill='black',
            font=font(32, ''),
        )
        page.paste(image.convert('RGB'), (85, y))
        # Cut outline 1 mm round the strip.
        draw.rectangle(
            [75, y - 10, 85 + STRIP_W_PX + 10 - 1, y + image.height + 10 - 1],
            outline=(160, 160, 160),
            width=2,
        )
        y += image.height + 200
    pages = [page]
    if plates:
        page, draw = sheet_page(
            "Type plates after nesseler's photos: print at 100 %, check the" ' bar is 100 mm'
        )
        # Layher's tall strip on the left, the white plates stacked to its right.
        right_x, right_y = 85 + 560 + 260, 330
        for ladder_id, spec in plates:
            image = type_plate(spec)
            if image.height > image.width:
                x, y = 85, 330
            else:
                x, y = right_x, right_y
                right_y += image.height + 300
            words, rows = f'{ladder_id}: {spec["where"]}'.split(), ['']
            for word in words:
                trial = f'{rows[-1]} {word}'.strip()
                if draw.textlength(text(trial), font=font(30, '')) > max(image.width, 560):
                    rows.append(word)
                else:
                    rows[-1] = trial
            for k, row_text in enumerate(rows):
                draw.text(
                    (x, y - 40 * (len(rows) - k) - 20),
                    text(row_text),
                    fill='black',
                    font=font(30, ''),
                )
            page.paste(image.convert('RGB'), (x, y))
            draw.rectangle(
                [x - 10, y - 10, x + image.width + 9, y + image.height + 9],
                outline=(160, 160, 160),
                width=2,
            )
        pages.append(page)
    pages[0].save(path, resolution=254.0, save_all=True, append_images=pages[1:])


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


def ladders(worlds: Path) -> list[dict]:
    """Return every ladder entry of every world file, in a fixed order."""
    found = []
    for path in sorted(worlds.glob('*.yaml')):
        found += yaml.safe_load(path.read_text()).get('ladders', [])
    return found


def ladder_ids(worlds: Path) -> list[str]:
    """Return every ladder id of every world file, in a fixed order."""
    return [ladder['id'] for ladder in ladders(worlds)]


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
                want = (
                    str(index)
                    if marker != 'qr'
                    else json.dumps(
                        {'id': ladder_id, 'next_inspection': DATES[state]}, separators=(',', ':')
                    )
                )
                if state != 'dirty' and read != want:
                    unreadable.append(f'{ladder_id}_{marker}_{state}')
                if state == 'dirty' and read is not None:
                    readable_dirty.append(f'{ladder_id}_{marker}')
    # The index each AprilTag and ArUco id stands for.
    (out / 'marker_ids.json').write_text(json.dumps(dict(enumerate(ids)), indent=1))
    print(f'Wrote {len(ids) * 12} labels for {len(ids)} ladders to {out}')
    plated = {
        ladder['id']: ladder['plate']
        for ladder in ladders(Path(__file__).resolve().parents[2] / 'sim/config/worlds')
        if ladder.get('plate')
    }
    for ladder_id, spec in plated.items():
        for state in DATES:
            image, lines = plate_label(spec, state, seed=ids.index(ladder_id))
            image.save(out / f'{ladder_id}_plate_{state}.png')
            (out / f'{ladder_id}_plate_{state}.json').write_text(
                json.dumps(
                    {'lines': lines, 'next_inspection': DATES[state]}, indent=1, ensure_ascii=False
                )
            )
            if spec.get('ean') and state != 'dirty' and read_ean(image) != str(spec['ean']):
                unreadable.append(f'{ladder_id}_plate_{state} (EAN)')
    print(f'Wrote plate labels for {len(plated)} ladders: {sorted(plated)}')
    stripped = {
        ladder['id']: ladder['strip']
        for ladder in ladders(Path(__file__).resolve().parents[2] / 'sim/config/worlds')
        if ladder.get('strip')
    }
    for ladder_id, spec in stripped.items():
        for state in DATES:
            image, lines = strip_label(spec, state)
            # Upright: the label quad maps the texture's height along its long side.
            image.rotate(90, expand=True).save(out / f'{ladder_id}_strip_{state}.png')
            (out / f'{ladder_id}_strip_{state}.json').write_text(
                json.dumps(
                    {'lines': lines, 'next_inspection': DATES[state]}, indent=1, ensure_ascii=False
                )
            )
            # OpenCV's detector does not read bars this flat (zxing-cpp, the label reader's,
            # does: tests/robot/tags/README.md), so a strip is not held to it.
    typed = {
        ladder['id']: ladder['type_plate']
        for ladder in ladders(Path(__file__).resolve().parents[2] / 'sim/config/worlds')
        if ladder.get('type_plate')
    }
    for ladder_id, spec in typed.items():
        if spec.get('pruefschild'):
            # The venue's orange inspection label (pruefschilder.pdf), already upright.
            Image.open(
                Path(__file__).resolve().parent / 'pruefschilder' / f'{spec["pruefschild"]}.png'
            ).save(out / f'{ladder_id}_typeplate_valid.png')
            continue
        # Upright on the stile: Layher's strip as it is, a white plate along the rail.
        image = type_plate(spec)
        (image if image.height > image.width else image.rotate(90, expand=True)).save(
            out / f'{ladder_id}_typeplate_valid.png'
        )
    printed = [(i, s) for i, s in stripped.items() if s.get('where')]
    if printed:
        print_sheet(
            printed, [(i, s) for i, s in typed.items() if s.get('where')], out / 'print_tags.pdf'
        )
    print(
        f'Wrote strip tags for {len(stripped)} ladders {sorted(stripped)}; print sheet for '
        f'{[i for i, _ in printed]}'
    )
    print(f'Dirty labels OpenCV still reads: {len(readable_dirty)} {readable_dirty}')
    if unreadable:
        sys.exit(f'Labels whose code does not read back: {unreadable}')


if __name__ == '__main__':
    main()
