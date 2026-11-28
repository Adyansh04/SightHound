"""Reads the labels on a run's inspected ladders: OCR and barcodes on every evidence frame, the
models' own readings from the review, the inspection sticker's due date, and per field whether the
sources agree.

    ros2 run sighthound_labels read_labels /sighthound/data/runs/<run> [--object L1]

Per object it writes `evidence/<object>/label.json` (the fields NervROS's form shows) and
`label_log.json` beside it: every text box each engine read, its height in pixels and whether it
was tall enough to count, and what the sticker reader saw per frame (disc, gap angle, scores), so a
run's reading replays offline. Python because the OCR engines
(RapidOCR, Tesseract) and the barcode reader (zxing-cpp) are Python libraries; it runs once per
inspected ladder, not in a loop.
"""

from __future__ import annotations

import argparse
import json
import subprocess
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from sighthound_labels.fields import Reading, agree
from sighthound_labels.sticker import StickerSettings, aggregate, frame_geometry, read_sticker


def load_config(path: Path | None) -> dict:
    """Return the reader's settings (config/labels.yaml, or the file given)."""
    if path is None:
        path = Path(get_package_share_directory('sighthound_labels')) / 'config' / 'labels.yaml'
    return yaml.safe_load(path.read_text())['label_reader']


def box_height_px(box: np.ndarray) -> float:
    """Return a text box's height in pixels: its shorter side, as text may run vertically."""
    p = np.asarray(box, dtype=np.float32).reshape(4, 2)
    sides = [float(np.linalg.norm(p[i] - p[(i + 1) % 4])) for i in range(4)]
    return min((sides[0] + sides[2]) / 2.0, (sides[1] + sides[3]) / 2.0)


def crop_box(image: np.ndarray, box: np.ndarray, scale: float) -> np.ndarray:
    """Return a text box cut out along its longer side and scaled; its reading direction is open."""
    p = np.asarray(box, dtype=np.float32).reshape(4, 2)
    w = float(np.linalg.norm(p[1] - p[0]))
    h = float(np.linalg.norm(p[3] - p[0]))
    out_w, out_h = max(int(w * scale), 1), max(int(h * scale), 1)
    target = np.array([[0, 0], [out_w, 0], [out_w, out_h], [0, out_h]], dtype=np.float32)
    crop = cv2.warpPerspective(image, cv2.getPerspectiveTransform(p, target), (out_w, out_h),
                               flags=cv2.INTER_LANCZOS4)
    if out_h > out_w * 1.5:
        crop = cv2.rotate(crop, cv2.ROTATE_90_CLOCKWISE)
    return crop


def enhance(crop: np.ndarray, clip: float) -> np.ndarray:
    """Return a crop as Tesseract reads it best: grey, local contrast (CLAHE), a mild sharpening."""
    grey = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY) if crop.ndim == 3 else crop
    grey = cv2.createCLAHE(clipLimit=clip, tileGridSize=(4, 4)).apply(grey)
    blur = cv2.GaussianBlur(grey, (0, 0), 1.0)
    return cv2.addWeighted(grey, 1.5, blur, -0.5, 0)


def tesseract(image: np.ndarray, lang: str) -> tuple[str, float]:
    """Return Tesseract's reading of one text line and its mean word confidence, 0 to 100."""
    ok, png = cv2.imencode('.png', image)
    if not ok:
        return '', 0.0
    try:
        done = subprocess.run(['tesseract', 'stdin', 'stdout', '-l', lang, '--psm', '7', 'tsv'],
                              input=png.tobytes(), capture_output=True, timeout=10, check=False)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return '', 0.0
    words, confs = [], []
    for line in done.stdout.decode('utf-8', 'replace').splitlines()[1:]:
        cols = line.split('\t')
        if len(cols) == 12 and cols[11].strip() and float(cols[10]) >= 0:
            words.append(cols[11].strip())
            confs.append(float(cols[10]))
    return ' '.join(words), (sum(confs) / len(confs) if confs else 0.0)


def upright_reading(crop: np.ndarray, lang: str) -> str:
    """Return Tesseract's reading of a crop the right way up: the likelier of it and its turn."""
    readings = [tesseract(c, lang) for c in (crop, cv2.rotate(crop, cv2.ROTATE_180))]
    return max(readings, key=lambda r: r[1])[0]


class Engines:
    """The OCR engines and the barcode reader, made once per run.

    Args:
        cfg: The reader's settings.
    """

    def __init__(self, cfg: dict) -> None:
        from rapidocr import LangRec, ModelType, OCRVersion, RapidOCR

        self.cfg = cfg
        self.sticker = StickerSettings.from_config(cfg.get('sticker'))
        #: PP-OCRv5 detection and its Latin recognition (German umlauts), on ONNX Runtime.
        self.rapid = RapidOCR(params={
            'Global.model_root_dir': cfg['model_dir'],
            'Det.ocr_version': OCRVersion.PPOCRV5,
            'Det.model_type': ModelType.MOBILE,
            'Rec.ocr_version': OCRVersion.PPOCRV5,
            'Rec.lang_type': LangRec.LATIN,
            'Rec.model_type': ModelType.MOBILE,
        })

    def read(self, image: np.ndarray, frame: str) -> tuple[list[Reading], list[tuple[str, str]],
                                                           list[dict]]:
        """Return one frame's readings, its barcodes, and the log of every text box."""
        import zxingcpp

        out = self.rapid(image)
        boxes = [] if out.boxes is None else list(out.boxes)
        texts = [] if out.txts is None else list(out.txts)
        scores = [] if out.scores is None else list(out.scores)
        rapid_lines, tess_lines, log = [], [], []
        for box, text, score in zip(boxes, texts, scores, strict=False):
            height = box_height_px(box)
            counted = height >= self.cfg['min_text_px'] and score >= self.cfg['min_score']
            second = ''
            if counted:
                rapid_lines.append(text)
                crop = crop_box(image, box, self.cfg['upscale'])
                second = upright_reading(enhance(crop, self.cfg['clahe_clip']),
                                         self.cfg['tesseract_lang'])
                if second:
                    tess_lines.append(second)
            log.append({'box': np.asarray(box).round(1).tolist(), 'height_px': round(height, 1),
                        'rapidocr': text, 'score': round(float(score), 3), 'counted': counted,
                        'tesseract': second})
        barcodes = [(b.text, frame) for b in zxingcpp.read_barcodes(image) if b.valid]
        readings = [Reading('rapidocr', tuple(rapid_lines), frame),
                    Reading('tesseract', tuple(tess_lines), frame)]
        return readings, barcodes, log


def model_readings(verdict: Path) -> list[Reading]:
    """Return the writing the review's models read on the object (`verdict.json` texts)."""
    try:
        texts = json.loads(verdict.read_text()).get('texts', [])
    except (OSError, ValueError):
        return []
    return [Reading('model', tuple(t['text'].splitlines()), (t.get('evidence') or [''])[0])
            for t in texts]


def read_object(folder: Path, verdict: Path, engines: Engines) -> dict:
    """Read one object's frames; write `label.json` and `label_log.json`; return its fields."""
    index = json.loads((folder / 'index.json').read_text())
    readings: list[Reading] = model_readings(verdict)
    barcodes: list[tuple[str, str]] = []
    log: dict[str, list[dict]] = {}
    stickers, sticker_log = [], {}
    for frame in index['frames']:
        image = cv2.imread(str(folder / frame['file']))
        if image is None:
            continue
        frame_readings, frame_codes, frame_log = engines.read(image, frame['id'])
        readings += frame_readings
        barcodes += frame_codes
        log[frame['id']] = frame_log
        roi, up = frame_geometry(frame, index)
        sticker = read_sticker(image, roi, up, engines.sticker)
        sticker_log[frame['id']] = sticker.to_log()
        if sticker.disc is not None:
            stickers.append((frame['id'], sticker))
    fields = {name: asdict(value) for name, value in agree(readings, barcodes).items()}
    fields.update({name: asdict(value) for name, value in aggregate(stickers).items()})
    (folder / 'label.json').write_text(json.dumps(fields, indent=1, ensure_ascii=False))
    (folder / 'label_log.json').write_text(json.dumps(
        {'settings': engines.cfg, 'frames': log, 'barcodes': barcodes,
         'model': [asdict(r) for r in readings if r.source == 'model'],
         'sticker': sticker_log},
        indent=1, ensure_ascii=False))
    return fields


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('run', type=Path, help='The run folder (holds evidence/ and review/)')
    parser.add_argument('--object', help='Only this object (L1); every inspected one by default')
    parser.add_argument('--config', type=Path, help='Another settings file than labels.yaml')
    args = parser.parse_args()
    engines = Engines(load_config(args.config))
    evidence = args.run / 'evidence'
    objects = [args.object] if args.object else sorted(
        p.parent.name for p in evidence.glob('*/index.json'))
    for name in objects:
        fields = read_object(evidence / name, args.run / 'review' / name / 'verdict.json', engines)
        summary = ', '.join(f'{k}={v["value"]} ({v["status"]})' for k, v in sorted(fields.items()))
        print(f'{name}: {summary or "no label field read"}', flush=True)


if __name__ == '__main__':
    main()
