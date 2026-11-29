"""Draws the ladder factory's textures: tiling PBR sets for each ladder material, alpha decals for
damage and dirt, and the printed parts (warning strip, duty-rating plate, out-of-service tag).

Tiling sets are 1024 px and repeat every ``TILE_M`` metres (build.py maps UVs in metres); each has
``<name>_diffuse.png``, ``<name>_roughness.png`` and ``<name>_normal.png`` (OpenGL). Decals are
RGBA, cut out by alpha. Seeded, so a rebuild draws the same pixels. Uses NumPy and Pillow (Isaac
Sim's Python has both); Python because it is asset generation. Run before build.py:

    /isaac-sim/python.sh assets/ladders/textures.py data/assets/ladders/textures/kit
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SIZE = 1024
#: Metres one tile covers (build.py's UV scale).
TILE_M = 0.5
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def font(size: int) -> ImageFont.ImageFont:
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default(size)


def smooth_noise(rng: np.random.Generator, size: int, cells: int) -> np.ndarray:
    """Return tileable value noise in [0, 1] with about ``cells`` features per side."""
    grid = rng.random((cells, cells))
    x = np.arange(size) * cells / size
    i0 = np.floor(x).astype(int)
    f = x - i0
    f = f * f * (3 - 2 * f)
    i1 = (i0 + 1) % cells
    rows = grid[i0][:, i0] * (1 - f)[None, :] + grid[i0][:, i1] * f[None, :]
    rows1 = grid[i1][:, i0] * (1 - f)[None, :] + grid[i1][:, i1] * f[None, :]
    return rows * (1 - f)[:, None] + rows1 * f[:, None]


def fractal(rng: np.random.Generator, size: int, base_cells: int, octaves: int = 4) -> np.ndarray:
    """Return tileable fractal noise in [0, 1]."""
    total, weight, amp = np.zeros((size, size)), 0.0, 1.0
    for k in range(octaves):
        total += amp * smooth_noise(rng, size, base_cells * 2**k)
        weight += amp
        amp *= 0.5
    return total / weight


def streaks(rng: np.random.Generator, size: int) -> np.ndarray:
    """Return streaks running along v (the part's long axis in build.py's UVs), in [-1, 1]."""
    line = rng.standard_normal(size)
    line = np.convolve(np.concatenate([line[-8:], line, line[:8]]), np.ones(9) / 9, 'same')[8:-8]
    return np.tile((line / np.abs(line).max())[None, :], (size, 1))


def scratches(rng: np.random.Generator, size: int, count: int, length: float) -> np.ndarray:
    """Return a mask of thin random scratches (1 on a scratch), tileable by wrapping."""
    mask = Image.new('L', (size, size), 0)
    draw = ImageDraw.Draw(mask)
    for _ in range(count):
        x, y = rng.uniform(0, size, 2)
        angle = rng.normal(0.0, 0.5) + (0 if rng.random() < 0.7 else np.pi / 2)
        n = rng.uniform(0.2, 1.0) * length * size
        dx, dy = np.cos(angle) * n, np.sin(angle) * n
        for ox in (-size, 0, size):
            for oy in (-size, 0, size):
                draw.line(
                    [(x + ox, y + oy), (x + dx + ox, y + dy + oy)],
                    fill=int(rng.uniform(120, 255)),
                    width=1,
                )
    return np.asarray(mask, dtype=float) / 255.0


def height_to_normal(height: np.ndarray, strength: float) -> np.ndarray:
    """Return an OpenGL normal map (uint8 RGB) of a tileable height field."""
    gx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * strength
    gy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * strength
    n = np.stack([-gx, gy, np.ones_like(height)], axis=-1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return ((n * 0.5 + 0.5) * 255).astype(np.uint8)


def save_set(
    out: Path,
    name: str,
    diffuse: np.ndarray,
    roughness: np.ndarray,
    height: np.ndarray,
    strength: float,
) -> None:
    """Write one tiling PBR set."""
    Image.fromarray((np.clip(diffuse, 0, 1) * 255).astype(np.uint8)).save(
        out / f'{name}_diffuse.png'
    )
    Image.fromarray((np.clip(roughness, 0, 1) * 255).astype(np.uint8)).save(
        out / f'{name}_roughness.png'
    )
    Image.fromarray(height_to_normal(height, strength)).save(out / f'{name}_normal.png')


def tint(grey: np.ndarray, colour) -> np.ndarray:
    return grey[..., None] * np.asarray(colour)[None, None, :]


# ------------------------------------------------------------------------------ PBR sets
def aluminium(
    out: Path, name: str, rng, base: float, rough: float, grime: float, oxide: float
) -> None:
    """Brushed aluminium with scratches, grime and (for old ladders) white oxide spots."""
    s = SIZE
    brushed = streaks(rng, s)
    # Fine, faint scratches: aluminium ladders scuff, they do not look scribbled on.
    scr = scratches(rng, s, 110, 0.08) * 0.5
    dirt = fractal(rng, s, 4)
    spots = (fractal(rng, s, 16) > 1 - oxide * 0.35).astype(float) * oxide
    shade = base + 0.025 * brushed + 0.025 * scr - grime * np.clip(dirt - 0.45, 0, 1)
    shade = shade + 0.12 * spots
    diffuse = tint(shade, (1.0, 1.0, 1.02))
    roughness = rough + 0.05 * brushed + 0.12 * scr + grime * 0.5 * dirt + 0.3 * spots
    save_set(out, name, diffuse, roughness, 0.6 * brushed - 0.6 * scr, 2.0)


def fiberglass(out: Path, name: str, rng, colour, fade: float) -> None:
    """Glossy pultruded fibreglass: fibre lines along the rail, sun fading, grime."""
    s = SIZE
    fibres = streaks(rng, s) * 0.5 + 0.5 * (smooth_noise(rng, s, 256) - 0.5)
    weave = np.sin(np.arange(s) * 2 * np.pi * 48 / s)[None, :] * 0.5
    fading = fractal(rng, s, 3)
    dirt = fractal(rng, s, 6)
    scr = scratches(rng, s, 90, 0.08)
    grey = 1.0 + 0.04 * fibres + 0.015 * weave - 0.12 * np.clip(dirt - 0.55, 0, 1)
    diffuse = tint(grey, colour)
    diffuse = diffuse + fade * np.clip(fading - 0.5, 0, 1)[..., None] * 0.6 + 0.25 * scr[..., None]
    roughness = 0.28 + 0.1 * fading * fade * 3 + 0.3 * scr + 0.2 * np.clip(dirt - 0.5, 0, 1)
    save_set(out, name, diffuse, roughness, 0.4 * fibres + 0.2 * weave - scr, 1.5)


def plastic(out: Path, name: str, rng, colour, rough: float) -> None:
    """Moulded plastic with fine grain, scuffs and grime."""
    s = SIZE
    grain = smooth_noise(rng, s, 200)
    scuff = scratches(rng, s, 140, 0.05)
    dirt = fractal(rng, s, 5)
    grey = 1.0 + 0.05 * (grain - 0.5) - 0.2 * np.clip(dirt - 0.5, 0, 1) + 0.18 * scuff
    save_set(
        out, name, tint(grey, colour), rough + 0.08 * grain + 0.25 * scuff, 0.8 * grain - scuff, 1.0
    )


def rubber(out: Path, rng) -> None:
    s = SIZE
    grain = fractal(rng, s, 64, 3)
    dust = fractal(rng, s, 6)
    grey = 0.04 + 0.03 * grain + 0.06 * np.clip(dust - 0.5, 0, 1)
    save_set(
        out,
        'rubber',
        tint(np.ones((s, s)), (1, 1, 1)) * grey[..., None],
        0.85 + 0.1 * grain,
        2.0 * grain,
        3.0,
    )


def tread(out: Path, rng) -> None:
    """Ribbed aluminium step tread: a ridge every 9 mm, dirt in the grooves."""
    s = SIZE
    ribs_per_tile = int(TILE_M / 0.009)
    phase = np.arange(s) * 2 * np.pi * ribs_per_tile / s
    ridge = np.clip(np.sin(phase), 0, 1) ** 0.4
    # Ridges run along the step (v) and repeat across its depth (u).
    height = np.tile(ridge[None, :], (s, 1))
    dirt = fractal(rng, s, 6)
    scr = scratches(rng, s, 100, 0.08) * 0.5
    shade = 0.74 + 0.14 * height - 0.22 * (1 - height) * dirt + 0.08 * scr
    rough = 0.45 + 0.3 * (1 - height) + 0.2 * dirt
    save_set(out, 'tread', tint(shade, (1.0, 1.0, 1.02)), rough, 3.0 * height - scr, 4.0)


def galvanised(out: Path, rng) -> None:
    """Galvanised steel: soft zinc spangle patches."""
    s = SIZE
    spangle = smooth_noise(rng, s, 160)
    spangle = np.round(spangle * 4) / 4 * 0.6 + 0.4 * spangle
    blend = fractal(rng, s, 8)
    shade = 0.6 + 0.08 * spangle + 0.05 * blend
    save_set(
        out, 'galvanised', tint(shade, (1.0, 1.0, 1.02)), 0.3 + 0.2 * spangle, 0.3 * spangle, 1.0
    )


def webbing(out: Path, rng, colour) -> None:
    """Woven polyester strap (spreader straps of German ladders)."""
    s = SIZE
    x = np.arange(s)
    weave = np.sin(x * 2 * np.pi * 160 / s)[None, :] * np.sin(x * 2 * np.pi * 40 / s)[:, None]
    dirt = fractal(rng, s, 4)
    grey = 1.0 + 0.12 * weave - 0.25 * np.clip(dirt - 0.5, 0, 1)
    save_set(out, 'webbing_red', tint(grey, colour), 0.8 + 0.1 * weave, weave, 2.0)


def woven_polypropylene(out: Path, rng) -> None:
    """Off-white woven polypropylene of big bags (FIBC), 1 m to a tile: a tape weave, folds and
    dust. A set of its own (``woven_polypropylene/{diffuse,roughness,normal}.png``), the layout of
    the worlds' textures."""
    s = SIZE
    x = np.arange(s)
    # 120 tapes to the metre: finer weaves alias at the cameras' distances.
    warp, weft = np.sin(x * 2 * np.pi * 120 / s)[None, :], np.sin(x * 2 * np.pi * 120 / s)[:, None]
    weave = np.sign(warp * weft) * (np.abs(warp) + np.abs(weft)) / 2
    folds, dust = fractal(rng, s, 3), fractal(rng, s, 6)
    grey = 0.93 + 0.04 * weave - 0.10 * folds - 0.35 * np.clip(dust - 0.55, 0, 1)
    folder = out / 'woven_polypropylene'
    folder.mkdir(exist_ok=True)
    diffuse = tint(grey, (0.90, 0.88, 0.82))
    Image.fromarray((np.clip(diffuse, 0, 1) * 255).astype(np.uint8)).save(folder / 'diffuse.png')
    Image.fromarray((np.clip(0.75 + 0.1 * weave, 0, 1) * 255).astype(np.uint8)).save(
        folder / 'roughness.png'
    )
    Image.fromarray(height_to_normal(0.4 * weave + 6.0 * folds, 1.5)).save(folder / 'normal.png')


def duct_tape(out: Path, rng) -> None:
    s = SIZE
    x = np.arange(s)
    mesh = 0.5 * (
        np.sin(x * 2 * np.pi * 120 / s)[None, :] + np.sin(x * 2 * np.pi * 120 / s)[:, None]
    )
    creases = scratches(rng, s, 60, 0.3)
    shade = 0.55 + 0.04 * mesh + 0.15 * creases
    save_set(
        out,
        'duct_tape',
        tint(shade, (1.0, 1.0, 1.03)),
        0.45 + 0.1 * mesh,
        0.4 * mesh + 2 * creases,
        1.5,
    )


# --------------------------------------------------------------------------------- decals
def blob_mask(rng, size: int, blobs: int, radius: tuple[float, float], soft: float) -> np.ndarray:
    """Return a mask of overlapping irregular blobs in [0, 1], away from the border."""
    yy, xx = np.mgrid[0:size, 0:size] / size
    mask = np.zeros((size, size))
    edge = fractal(rng, size, 8, 3)
    for _ in range(blobs):
        cx, cy = rng.uniform(0.3, 0.7, 2)
        r = rng.uniform(*radius)
        d = np.hypot(xx - cx, yy - cy) / r + 0.35 * (edge - 0.5)
        mask = np.maximum(mask, np.clip((1 - d) / soft, 0, 1))
    return mask


def save_decal(out: Path, name: str, rgb, alpha: np.ndarray) -> None:
    rgb = (
        np.broadcast_to(np.asarray(rgb, dtype=float), alpha.shape + (3,))
        if np.ndim(rgb) == 1
        else rgb
    )
    rgba = np.concatenate([np.clip(rgb, 0, 1), np.clip(alpha, 0, 1)[..., None]], axis=-1)
    Image.fromarray((rgba * 255).astype(np.uint8), 'RGBA').save(out / f'decal_{name}.png')


def decals(out: Path, rng) -> None:
    s = 512
    noise = fractal(rng, s, 16, 3)
    oil = blob_mask(rng, s, 5, (0.08, 0.22), 0.25)
    save_decal(out, 'oil', np.stack([0.06 + 0.04 * noise] * 3, -1) * [1.0, 0.9, 0.7], oil * 0.92)
    paint = blob_mask(rng, s, 3, (0.05, 0.15), 0.08)
    for _ in range(40):
        cx, cy, r = rng.uniform(0.15, 0.85), rng.uniform(0.15, 0.85), rng.uniform(0.005, 0.03)
        yy, xx = np.mgrid[0:s, 0:s] / s
        paint = np.maximum(paint, (np.hypot(xx - cx, yy - cy) < r).astype(float))
    save_decal(out, 'paint_white', [0.93, 0.93, 0.9], paint)
    save_decal(out, 'paint_blue', [0.1, 0.25, 0.65], paint[::-1])
    mud = blob_mask(rng, s, 7, (0.1, 0.25), 0.4)
    save_decal(
        out, 'mud', np.stack([0.32, 0.24, 0.15], -1) * (0.8 + 0.4 * noise[..., None]), mud * 0.95
    )
    # Crushed fibreglass: a frayed white patch with fibres along the rail.
    fibres = np.clip(streaks(rng, s) * 0.5 + 0.5, 0, 1) ** 2
    patch = blob_mask(rng, s, 2, (0.15, 0.3), 0.3)
    save_decal(
        out,
        'crushed_fibres',
        np.stack([0.95, 0.93, 0.86], -1) * (0.75 + 0.25 * fibres[..., None]),
        np.clip(patch * (0.6 + 0.6 * fibres), 0, 1),
    )
    # A crack: a dark jagged line across the decal.
    crack = Image.new('L', (s, s), 0)
    draw = ImageDraw.Draw(crack)
    x, y = 0.0, s * 0.5
    points = [(x, y)]
    while x < s:
        x += rng.uniform(8, 24)
        y = np.clip(y + rng.normal(0, 10), s * 0.3, s * 0.7)
        points.append((x, y))
    draw.line(points, fill=255, width=5)
    for px, py in points[2::4]:
        draw.line(
            [(px, py), (px + rng.uniform(-30, 30), py + rng.uniform(-40, 40))], fill=200, width=2
        )
    save_decal(out, 'crack', [0.04, 0.04, 0.04], np.asarray(crack, dtype=float) / 255)
    corrosion = (fractal(rng, s, 24, 3) > 0.62).astype(float) * blob_mask(
        rng, s, 4, (0.2, 0.35), 0.5
    )
    save_decal(
        out,
        'corrosion',
        np.stack([0.85, 0.85, 0.82], -1) * (0.8 + 0.2 * noise[..., None]),
        corrosion * 0.9,
    )
    rust = blob_mask(rng, s, 6, (0.05, 0.18), 0.3) * (0.5 + 0.5 * noise)
    save_decal(out, 'rust', np.stack([0.45, 0.2, 0.08], -1) * (0.7 + 0.5 * noise[..., None]), rust)


# --------------------------------------------------------------------------- printed parts
def warning_strip(out: Path, rng) -> None:
    """A vertical pictogram strip (ladder safety warnings), 40 x 400 mm at 2 px/mm."""
    w, h = 80, 800
    img = Image.new('RGBA', (w, h), (250, 250, 245, 255))
    draw = ImageDraw.Draw(img)
    colours = [(230, 30, 30), (250, 200, 0), (20, 90, 180), (20, 140, 60), (30, 30, 30)]
    y = 6
    while y < h - 70:
        c = colours[int(rng.integers(len(colours)))]
        draw.rectangle([6, y, w - 6, y + 62], fill=c)
        glyph = int(rng.integers(3))
        if glyph == 0:  # a warning triangle
            draw.polygon([(w / 2, y + 10), (w - 16, y + 52), (16, y + 52)], fill=(255, 255, 255))
            draw.rectangle([w / 2 - 2, y + 24, w / 2 + 2, y + 40], fill=(0, 0, 0))
        elif glyph == 1:  # a person on a ladder
            draw.ellipse([w / 2 - 6, y + 8, w / 2 + 6, y + 20], fill=(255, 255, 255))
            draw.line([(w / 2, y + 20), (w / 2, y + 40)], fill=(255, 255, 255), width=4)
            for k in range(4):
                draw.line(
                    [(18, y + 22 + 9 * k), (w - 18, y + 22 + 9 * k)], fill=(255, 255, 255), width=2
                )
        else:  # a no-symbol
            draw.ellipse([14, y + 8, w - 14, y + 54], outline=(255, 255, 255), width=5)
            draw.line([(22, y + 46), (w - 22, y + 16)], fill=(255, 255, 255), width=5)
        y += 70
    img.save(out / 'print_warning_strip.png')
    # Peeled: the lower half torn off and the rest scuffed.
    peeled = np.asarray(img).astype(float) / 255
    alpha = np.ones((h, w))
    edge = h * 0.45 + 40 * (smooth_noise(rng, w, 8)[0] - 0.5)
    alpha[np.arange(h)[:, None] > edge[None, :]] = 0
    wear = smooth_noise(rng, max(h, w), 40)[:h, :w]
    peeled[..., :3] = peeled[..., :3] * (0.75 + 0.25 * wear[..., None])
    peeled[..., 3] = alpha * (wear > 0.25)
    Image.fromarray((peeled * 255).astype(np.uint8), 'RGBA').save(
        out / 'print_warning_strip_peeled.png'
    )


def duty_plate(out: Path) -> None:
    """A duty-rating plate (EN 131 class and load), 60 x 120 mm at 4 px/mm."""
    img = Image.new('RGBA', (240, 480), (20, 70, 150, 255))
    draw = ImageDraw.Draw(img)
    draw.rectangle([10, 10, 230, 470], outline=(255, 255, 255), width=4)
    for i, (text, size) in enumerate(
        (
            ('EN 131-1', 34),
            ('PROFESSIONAL', 26),
            ('max', 30),
            ('150 kg', 54),
            ('TYPE IA', 40),
            ('136 kg', 40),
        )
    ):
        draw.text((24, 30 + 70 * i), text, fill=(255, 255, 255), font=font(size))
    img.save(out / 'print_duty_plate.png')


def tag(out: Path) -> None:
    """The out-of-service tag tied to a damaged ladder, 75 x 140 mm at 4 px/mm."""
    img = Image.new('RGBA', (300, 560), (245, 240, 225, 255))
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, 300, 140], fill=(200, 20, 20))
    draw.text((20, 30), 'DANGER', fill=(255, 255, 255), font=font(60))
    draw.ellipse([130, 160, 170, 200], outline=(80, 80, 80), width=6)
    for i, text in enumerate(('DO NOT', 'USE', 'GESPERRT', 'NICHT', 'BENUTZEN')):
        draw.text((20, 220 + 62 * i), text, fill=(20, 20, 20), font=font(50))
    img.save(out / 'print_tag_do_not_use.png')


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/assets/ladders/textures/kit')
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(131)
    aluminium(out, 'aluminium', rng, base=0.74, rough=0.28, grime=0.10, oxide=0.0)
    aluminium(out, 'aluminium_worn', rng, base=0.66, rough=0.4, grime=0.25, oxide=0.6)
    fiberglass(out, 'fiberglass_orange', rng, (0.82, 0.20, 0.04), fade=0.15)
    fiberglass(out, 'fiberglass_yellow', rng, (0.90, 0.68, 0.05), fade=0.15)
    fiberglass(out, 'fiberglass_blue', rng, (0.08, 0.28, 0.62), fade=0.2)
    plastic(out, 'plastic_yellow', rng, (0.93, 0.72, 0.05), 0.45)
    plastic(out, 'plastic_black', rng, (0.035, 0.035, 0.035), 0.55)
    plastic(out, 'plastic_grey', rng, (0.24, 0.25, 0.26), 0.55)
    rubber(out, rng)
    tread(out, rng)
    galvanised(out, rng)
    webbing(out, rng, (0.62, 0.05, 0.04))
    duct_tape(out, rng)
    decals(out, rng)
    warning_strip(out, rng)
    duty_plate(out)
    tag(out)
    # Last, so the random draws above, and the ladders' textures, stay as they were.
    woven_polypropylene(out, rng)
    print(f'Wrote the ladder textures to {out}')


if __name__ == '__main__':
    main()
