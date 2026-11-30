"""Scores SAM 3.1's ladder masks (tests/sim/segment_frames.py) against the simulator's true masks
(runs with GT_MASKS=true). For each prompt, all prompts together, and each score threshold: the
share of visible ladders found, false ladders per frame and the masks' overlap; then, for the best
setting, the same by ladder, camera and distance, with sheets of the misses and false ladders.
Runs with NumPy and OpenCV:

    python3 tests/sim/score_segmentation.py <report dir> data/sim/runs/<run>/masks [...]

Writes report.md, scores.json and sheets/*.jpg into the report directory. Sim-only tooling, so
Python.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import cv2
import numpy as np

#: A ladder showing fewer pixels is not counted: neither needed nor a false ladder.
MIN_PX = 400
#: A mask finds a ladder when it covers this share of the ladder's visible pixels ...
COVER = 0.4
#: ... and this share of the mask lies in the ladder's box. Ladders are see-through: a mask that
#: fills the gaps between the rungs still finds its ladder.
INSIDE = 0.6
#: A mask with less than this share in every ladder's box is a false ladder; one in between is a
#: part (a piece of a ladder, or a ladder run together with what stands behind it).
FALSE_INSIDE = 0.1
THRESHOLDS = (0.3, 0.4, 0.5, 0.6, 0.7)
#: Distance bins of a ladder's visible pixels (median depth), m.
BINS = ((0.0, 2.0), (2.0, 4.0), (4.0, 6.0), (6.0, 99.0))
#: Bins of how far a camera looks below the horizon, degrees (postures tilt the B2's cameras).
PITCH_BINS = ((-90.0, -10.0), (-10.0, 10.0), (10.0, 35.0), (35.0, 55.0), (55.0, 90.0))
#: Ladders closer than this must be found: canopy maps masks up to 4.5 m of depth, m.
NEAR_M = 4.0
#: The best setting has at most this many false ladders per frame.
MAX_FALSE_PER_FRAME = 0.01
#: A prompt joins the greedy set only if it finds this much more of the near ladders.
MIN_GAIN = 0.01
#: The true-mask value of the robot's own body (sim/sensors.py MaskRecorder).
ROBOT_VALUE = 255


def run_lengths(mask: np.ndarray) -> list[int]:
    """Return a mask's run lengths, rows first, starting with a run of zeros (maybe empty)."""
    flat = mask.ravel() > 127
    edges = np.flatnonzero(flat[1:] != flat[:-1]) + 1
    runs = np.diff(np.concatenate(([0], edges, [flat.size])))
    return ([0] if flat[0] else []) + runs.tolist()


def decode(runs: list[int], height: int, width: int) -> np.ndarray:
    """Return the mask of run lengths (rows first, starting with a run of zeros)."""
    return np.repeat(np.arange(len(runs)) % 2 == 1, runs).reshape(height, width)


def load(dirs: list[Path]) -> list[dict]:
    """Return every segmented frame: its image path, true ladders and SAM's masks with overlaps."""
    frames = []
    for root in dirs:
        ladders = json.loads((root / 'ladders.json').read_text())['ladders']
        truth = {lad['id']: lad for lad in ladders}
        order = [lad['id'] for lad in ladders]
        predicted = {}
        for line in (root / 'predictions.jsonl').read_text().splitlines():
            entry = json.loads(line)
            predicted[entry['frame']] = entry
        # Whole lines only: the simulator may be writing the next one.
        text = (root / 'frames.jsonl').read_text()
        for line in text[: text.rfind('\n') + 1].splitlines():
            frame = json.loads(line)
            entry = predicted.get(frame['frame'])
            if entry is None:
                continue
            ids = cv2.imread(str(root / f'{frame["frame"]}_ids.png'), cv2.IMREAD_UNCHANGED)
            height, width = ids.shape
            for seen in frame['ladders'].values():
                u0, v0, u1, v1 = seen['box']
                seen['clipped'] = u0 <= 0 or v0 <= 0 or u1 >= width - 1 or v1 >= height - 1
            preds = []
            for s in entry['segments']:
                x, y, w, h = s['roi']
                crop = decode(s['rle'], h, w)[: ids.shape[0] - y, : ids.shape[1] - x]
                area = int(crop.sum())
                if area == 0:
                    continue
                sub = ids[y : y + crop.shape[0], x : x + crop.shape[1]]
                stats = []
                for lid, seen in frame['ladders'].items():
                    inter = int((crop & (sub == order.index(lid) + 1)).sum())
                    u0, v0, u1, v1 = seen['box']
                    in_box = int(
                        crop[
                            max(v0 - y, 0) : max(v1 - y + 1, 0), max(u0 - x, 0) : max(u1 - x + 1, 0)
                        ].sum()
                    )
                    stats.append(
                        (
                            lid,
                            inter / seen['px'],
                            in_box / area,
                            inter / (area + seen['px'] - inter),
                        )
                    )
                preds.append(
                    {
                        'prompt': s['prompt'],
                        'score': s['score'],
                        'roi': s['roi'],
                        'rle': s['rle'],
                        'stats': stats,
                        'on_robot': int((crop & (sub == ROBOT_VALUE)).sum()) / area,
                    }
                )
            # The optical axis' elevation: the tilt a posture gives the camera.
            pitch_deg = float(np.degrees(np.arcsin(-frame['T_world_optical'][2][2])))
            frames.append(
                {
                    'key': f'{root.parent.name}/{frame["frame"]}',
                    'root': root,
                    'stem': frame['frame'],
                    'camera': frame['camera'],
                    'pitch_deg': pitch_deg,
                    'ladders': frame['ladders'],
                    'truth': truth,
                    'preds': preds,
                    'latency_s': entry['latency_s'],
                    'prompts': entry['prompts'],
                }
            )
    return frames


def evaluate(frames: list[dict], prompts: set[str], threshold: float) -> dict:
    """Match one setting's masks to the true ladders, frame by frame, best score first."""
    views, false, parts, duplicates = [], [], 0, 0
    for frame in frames:
        preds = sorted(
            (p for p in frame['preds'] if p['prompt'] in prompts and p['score'] >= threshold),
            key=lambda p: -p['score'],
        )
        matched: dict[str, float] = {}
        for p in preds:
            fits = [
                (iou, lid)
                for lid, cover, inside, iou in p['stats']
                if cover >= COVER and inside >= INSIDE
            ]
            free = [fit for fit in fits if fit[1] not in matched]
            if free:
                iou, lid = max(free)
                matched[lid] = iou
            elif fits:
                duplicates += 1
            elif max((inside for _, _, inside, _ in p['stats']), default=0.0) < FALSE_INSIDE:
                false.append((frame, p))
            else:
                parts += 1
        for lid, seen in frame['ladders'].items():
            if seen['px'] >= MIN_PX:
                views.append(
                    {
                        'frame': frame,
                        'ladder': lid,
                        'camera': frame['camera'],
                        'distance_m': seen['distance_m'],
                        'clipped': seen['clipped'],
                        'found': lid in matched,
                        'iou': matched.get(lid),
                    }
                )
    return {'views': views, 'false': false, 'parts': parts, 'duplicates': duplicates}


def share(views: list[dict]) -> str:
    """Return found / all as a share with the counts."""
    if not views:
        return '-'
    found = sum(v['found'] for v in views)
    return f'{found / len(views):.0%} ({found}/{len(views)})'


def summary(result: dict, n_frames: int) -> dict:
    """Return a setting's headline numbers."""
    views = result['views']
    near = [v for v in views if v['distance_m'] < NEAR_M]
    ious = [v['iou'] for v in views if v['found']]
    whole = [v for v in near if not v['clipped']]
    return {
        'found': sum(v['found'] for v in views) / max(len(views), 1),
        'found_near': sum(v['found'] for v in near) / max(len(near), 1),
        'found_whole_near': sum(v['found'] for v in whole) / max(len(whole), 1),
        'false_per_frame': len(result['false']) / max(n_frames, 1),
        'on_robot_per_frame': sum(p['on_robot'] >= 0.5 for _, p in result['false'])
        / max(n_frames, 1),
        'parts_per_frame': result['parts'] / max(n_frames, 1),
        'mean_iou': float(np.mean(ious)) if ious else 0.0,
    }


def greedy(frames: list[dict], prompts: list[str], threshold: float) -> list[str]:
    """Return prompts picked one at a time, each the one that finds the most more near ladders
    while false ladders stay at most MAX_FALSE_PER_FRAME, until none adds MIN_GAIN."""
    chosen: list[str] = []
    best = 0.0
    while True:
        trials = []
        for prompt in prompts:
            if prompt in chosen:
                continue
            s = summary(evaluate(frames, {*chosen, prompt}, threshold), len(frames))
            if s['false_per_frame'] <= MAX_FALSE_PER_FRAME:
                trials.append((s['found_near'], s['found'], prompt))
        if not trials:
            return chosen
        near, _, prompt = max(trials)
        if chosen and near < best + MIN_GAIN:
            return chosen
        chosen.append(prompt)
        best = near


def thumbnail(frame: dict, preds: list[dict], ladder: str | None, caption: str) -> np.ndarray:
    """Return a frame with one ladder's true outline (green) and the masks (red), captioned."""
    image = cv2.imread(str(frame['root'] / f'{frame["stem"]}.png'))
    overlay = image.copy()
    for p in preds:
        x, y, w, h = p['roi']
        crop = decode(p['rle'], h, w)[: image.shape[0] - y, : image.shape[1] - x]
        region = overlay[y : y + crop.shape[0], x : x + crop.shape[1]]
        region[crop] = (0, 0, 255)
    image = cv2.addWeighted(overlay, 0.45, image, 0.55, 0)
    for p in preds:
        x, y, w, h = p['roi']
        cv2.rectangle(image, (x, y), (x + w, y + h), (0, 0, 255), 3)
        cv2.putText(
            image,
            f'{p["prompt"]} {p["score"]:.2f}',
            (x + 4, y + 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
    if ladder is not None:
        order = list(frame['truth'])
        ids = cv2.imread(str(frame['root'] / f'{frame["stem"]}_ids.png'), cv2.IMREAD_UNCHANGED)
        contours, _ = cv2.findContours(
            (ids == order.index(ladder) + 1).astype(np.uint8),
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )
        cv2.drawContours(image, contours, -1, (0, 255, 0), 2)
    scale = 424 / image.shape[1]
    image = cv2.resize(image, (424, int(image.shape[0] * scale)), interpolation=cv2.INTER_AREA)
    cv2.rectangle(image, (0, 0), (424, 18), (0, 0, 0), -1)
    cv2.putText(
        image, caption, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA
    )
    return image


def sheet(path: Path, tiles: list[np.ndarray], columns: int = 4) -> None:
    """Write thumbnails as a grid image."""
    if not tiles:
        return
    height = max(t.shape[0] for t in tiles)
    tiles = [
        cv2.copyMakeBorder(t, 0, height - t.shape[0], 0, 0, cv2.BORDER_CONSTANT) for t in tiles
    ]
    tiles += [np.zeros_like(tiles[0])] * (-len(tiles) % columns)
    rows = [np.hstack(tiles[i : i + columns]) for i in range(0, len(tiles), columns)]
    cv2.imwrite(str(path), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])


def main() -> None:
    out = Path(sys.argv[1])
    frames = load([Path(arg) for arg in sys.argv[2:]])
    (out / 'sheets').mkdir(parents=True, exist_ok=True)
    prompts = frames[0]['prompts']
    settings = {(p, t): [p] for p in prompts for t in THRESHOLDS}
    settings.update({('all prompts', t): list(prompts) for t in THRESHOLDS})
    for t in THRESHOLDS:
        picked = greedy(frames, prompts, t)
        if len(picked) > 1:
            settings[(' + '.join(picked), t)] = picked
    rows, results = [], {}
    for (name, threshold), chosen in settings.items():
        result = evaluate(frames, set(chosen), threshold)
        results[(name, threshold)] = (set(chosen), result)
        rows.append({'prompt': name, 'threshold': threshold, **summary(result, len(frames))})
    clean = [r for r in rows if r['false_per_frame'] <= MAX_FALSE_PER_FRAME]
    best = (
        max(clean, key=lambda r: (r['found_near'], r['found']))
        if clean
        else min(rows, key=lambda r: r['false_per_frame'])
    )
    chosen, result = results[(best['prompt'], best['threshold'])]
    views = result['views']
    latency = np.array([f['latency_s'] for f in frames]) * 1000
    cameras = sorted({f['camera'] for f in frames})
    per_camera = ', '.join(f'{c} {sum(f["camera"] == c for f in frames)}' for c in cameras)
    lines = [
        '# SAM 3.1 on the simulated ladders',
        '',
        f'{len(frames)} frames ({per_camera}), '
        f'{len(views)} ladder views of at least {MIN_PX} px. One request per frame with '
        f'{len(prompts)} prompts: {np.median(latency):.0f} ms median, '
        f'{np.percentile(latency, 95):.0f} ms 95th percentile.',
        '',
        f"Found: a mask covers {COVER:.0%} of the ladder's pixels with {INSIDE:.0%} of it in the "
        f"ladder's box. False: under {FALSE_INSIDE:.0%} of the mask in any ladder's box (on the "
        f"robot: half of it on the B2's own body). Near: under {NEAR_M} m. Whole: the ladder's "
        f'box does not touch the image border. Greedy sets: prompts added while each finds '
        f'{MIN_GAIN:.0%} more near ladders and false ones stay at most {MAX_FALSE_PER_FRAME} a '
        f'frame.',
        '',
        '## Prompts and thresholds',
        '',
        '| prompts | threshold | found | found near | found near, whole | false / frame | '
        'false on the robot / frame | parts / frame | IoU |',
        '|---|---|---|---|---|---|---|---|---|',
    ]
    for r in rows:
        lines.append(
            f'| {r["prompt"]} | {r["threshold"]} | {r["found"]:.0%} | '
            f'{r["found_near"]:.0%} | {r["found_whole_near"]:.0%} | '
            f'{r["false_per_frame"]:.3f} | {r["on_robot_per_frame"]:.3f} | '
            f'{r["parts_per_frame"]:.3f} | {r["mean_iou"]:.2f} |'
        )
    lines += [
        '',
        f'## Best: "{best["prompt"]}" at {best["threshold"]}',
        '',
        f'Most found near with at most {MAX_FALSE_PER_FRAME} false ladders a frame.',
        '',
        '| run | ladder | type | placement | found near | found |',
        '|---|---|---|---|---|---|',
    ]
    runs = {f['root']: f['truth'] for f in frames}
    for root, truth in runs.items():
        for lid, lad in truth.items():
            mine = [v for v in views if v['ladder'] == lid and v['frame']['root'] == root]
            near = [v for v in mine if v['distance_m'] < NEAR_M]
            lines.append(
                f'| {root.parent.name} | {lid} | {lad["type"]} | {lad["placement"]} | '
                f'{share(near)} | {share(mine)} |'
            )
    lines += ['', '| camera | found near | found near, whole | found |', '|---|---|---|---|']
    for camera in cameras:
        mine = [v for v in views if v['camera'] == camera]
        near = [v for v in mine if v['distance_m'] < NEAR_M]
        lines.append(
            f'| {camera} | {share(near)} | '
            f'{share([v for v in near if not v["clipped"]])} | {share(mine)} |'
        )
    lines += ['', '| camera | looking down by | found near | found |', '|---|---|---|---|']
    for camera in cameras:
        for lo, hi in PITCH_BINS:
            mine = [
                v for v in views if v['camera'] == camera and lo <= v['frame']['pitch_deg'] < hi
            ]
            if mine:
                near = [v for v in mine if v['distance_m'] < NEAR_M]
                lines.append(
                    f'| {camera} | {lo:.0f} to {hi:.0f} deg | {share(near)} | ' f'{share(mine)} |'
                )
    lines += ['', '| distance | found |', '|---|---|']
    for lo, hi in BINS:
        lines.append(
            f'| {lo:.0f} to {hi:.0f} m | '
            f'{share([v for v in views if lo <= v["distance_m"] < hi])} |'
        )

    def shown(frame: dict) -> list[dict]:
        return [
            p for p in frame['preds'] if p['prompt'] in chosen and p['score'] >= best['threshold']
        ]

    misses = sorted(
        (v for v in views if not v['found'] and v['distance_m'] < NEAR_M),
        key=lambda v: v['distance_m'],
    )
    sheet(
        out / 'sheets' / 'misses_near.jpg',
        [
            thumbnail(
                v['frame'],
                shown(v['frame']),
                v['ladder'],
                f'{v["frame"]["key"]} {v["ladder"]} {v["distance_m"]} m missed'
                f'{" (cut off)" if v["clipped"] else ""}',
            )
            for v in misses[:24]
        ],
    )
    sheet(
        out / 'sheets' / 'false.jpg',
        [
            thumbnail(frame, [p], None, f'{frame["key"]} false {p["prompt"]} {p["score"]:.2f}')
            for frame, p in result['false'][:24]
        ],
    )
    hits = [v for v in views if v['found']]
    sample = [hits[i] for i in np.linspace(0, len(hits) - 1, min(len(hits), 16)).astype(int)]
    sheet(
        out / 'sheets' / 'found.jpg',
        [
            thumbnail(
                v['frame'],
                shown(v['frame']),
                v['ladder'],
                f'{v["frame"]["key"]} {v["ladder"]} {v["distance_m"]} m',
            )
            for v in sample
        ],
    )
    lines += [
        '',
        'Sheets: `sheets/misses_near.jpg` (near ladders missed, nearest first; green: '
        'the ladder, red: the masks), `sheets/false.jpg`, `sheets/found.jpg`.',
    ]
    (out / 'report.md').write_text('\n'.join(lines) + '\n')
    (out / 'scores.json').write_text(json.dumps({'settings': rows, 'best': best}, indent=1))
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
