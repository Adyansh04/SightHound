"""Calibrates a camera from capture_frames.py's frames of the calibration board (board.py): fits a
pinhole camera with OpenCV's five-coefficient (plumb_bob) and eight-coefficient (rational)
distortion and a fisheye (equidistant) one, drops views that fit far worse than the rest, and
keeps the model that fits the image's edges best (the simpler on a tie). Writes the camera_info
YAML gscam reads, a JSON report of every model, an undistorted frame to check straight lines by
eye, and prints the values for the sensor profile.

    python3 tests/robot/calibration/calibrate.py data/calibration/front_optical \\
        --camera front_optical

Python: offline calibration tooling.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from board import Board, Detection  # noqa: E402

#: Views fitting worse than this many times the median view RMS (and over 0.5 px) are dropped.
OUTLIER_FACTOR = 3.0
#: Share of the image's half diagonal beyond which a corner counts as at the edge.
EDGE_SHARE = 0.6
#: Models whose RMS lies within this of the best one tie, px: the simpler wins.
TIE_PX = 0.05
TERMINATION = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-9)


@dataclass
class Fit:
    """One model fitted to the views kept.

    Args:
        model: 'plumb_bob', 'rational_polynomial' or 'equidistant' (ROS camera_info's names).
        k: The camera matrix, 3 x 3.
        d: The distortion coefficients.
        rms_px: RMS reprojection error over all corners, px.
        edge_rms_px: The same over the corners at the image's edge, px.
        view_rms_px: Each kept view's RMS, px.
        views: The indices of the views kept.
    """

    model: str
    k: np.ndarray
    d: np.ndarray
    rms_px: float
    edge_rms_px: float
    view_rms_px: list[float] = field(default_factory=list)
    views: list[int] = field(default_factory=list)


def detections(frames: Path, board: Board) -> tuple[list[Detection], tuple[int, int], list[Path]]:
    """Find the board in every PNG of a folder.

    Returns:
        The detections (the whole board), the image size (width, height) and their files.

    Raises:
        ValueError: If the folder has no usable frame or the frames differ in size.
    """
    found, files, size = [], [], None
    for path in sorted(frames.glob('*.png')):
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        frame_size = (gray.shape[1], gray.shape[0])
        if size is not None and frame_size != size:
            raise ValueError(f'{path} is {frame_size}, the others {size}')
        size = frame_size
        hit = board.detect(gray, min_corners=0)
        if hit is not None:
            found.append(hit)
            files.append(path)
    if len(found) < 8 or size is None:
        raise ValueError(f'{frames}: {len(found)} frames show the board, at least 8 are needed')
    return found, size, files


def _errors(
    model: str, k: np.ndarray, d: np.ndarray, hit: Detection, rvec: np.ndarray, tvec: np.ndarray
) -> np.ndarray:
    """Return each corner's reprojection error in one view, px."""
    obj = hit.object_points.reshape(-1, 1, 3).astype(np.float64)
    if model == 'equidistant':
        projected, _ = cv2.fisheye.projectPoints(obj, rvec, tvec, k, d)
    else:
        projected, _ = cv2.projectPoints(obj, rvec, tvec, k, d)
    return np.linalg.norm(projected.reshape(-1, 2) - hit.image_points, axis=1)


def _fit_once(model: str, hits: list[Detection], size: tuple[int, int]) -> tuple | None:
    """Fit one model to the views; return (k, d, rvecs, tvecs), or None when it fails."""
    obj = [h.object_points.reshape(-1, 1, 3).astype(np.float64) for h in hits]
    img = [h.image_points.reshape(-1, 1, 2).astype(np.float64) for h in hits]
    try:
        if model == 'equidistant':
            k, d = np.eye(3), np.zeros((4, 1))
            flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
            _, k, d, rvecs, tvecs = cv2.fisheye.calibrate(
                obj, img, size, k, d, flags=flags, criteria=TERMINATION
            )
        else:
            flags = cv2.CALIB_RATIONAL_MODEL if model == 'rational_polynomial' else 0
            _, k, d, rvecs, tvecs = cv2.calibrateCamera(
                [o.astype(np.float32) for o in obj],
                [i.astype(np.float32) for i in img],
                size,
                None,
                None,
                flags=flags,
                criteria=TERMINATION,
            )
    except cv2.error:
        return None
    return k, d.reshape(-1), rvecs, tvecs


def fit(model: str, hits: list[Detection], size: tuple[int, int]) -> Fit | None:
    """Fit one model, drop outlier views once, and score it.

    Args:
        model: The model's camera_info name.
        hits: The board in each view.
        size: The image's width and height, px.

    Returns:
        The fit, or None when the model cannot be fitted to these views.
    """
    views = list(range(len(hits)))
    for _ in range(2):
        result = _fit_once(model, [hits[i] for i in views], size)
        if result is None:
            return None
        k, d, rvecs, tvecs = result
        errors = [_errors(model, k, d, hits[i], rvecs[n], tvecs[n]) for n, i in enumerate(views)]
        view_rms = np.array([np.sqrt(np.mean(e**2)) for e in errors])
        bad = view_rms > max(OUTLIER_FACTOR * np.median(view_rms), 0.5)
        if not bad.any() or len(views) - bad.sum() < 8:
            break
        views = [i for i, b in zip(views, bad, strict=True) if not b]
    all_errors = np.concatenate(errors)
    points = np.concatenate([hits[i].image_points for i in views])
    centre = np.array([k[0, 2], k[1, 2]])
    edge = np.linalg.norm(points - centre, axis=1) > EDGE_SHARE * np.hypot(*size) / 2
    edge_rms = float(np.sqrt(np.mean(all_errors[edge] ** 2))) if edge.any() else float('nan')
    return Fit(
        model=model,
        k=k,
        d=d,
        rms_px=float(np.sqrt(np.mean(all_errors**2))),
        edge_rms_px=edge_rms,
        view_rms_px=view_rms.round(3).tolist(),
        views=views,
    )


def choose(fits: list[Fit]) -> Fit:
    """Return the fit with the lowest edge error, the simplest of those tying with it."""
    usable = [f for f in fits if f is not None]
    best = min(f.edge_rms_px if np.isfinite(f.edge_rms_px) else f.rms_px for f in usable)
    order = {'plumb_bob': 0, 'equidistant': 1, 'rational_polynomial': 2}
    tied = [
        f
        for f in usable
        if (f.edge_rms_px if np.isfinite(f.edge_rms_px) else f.rms_px) <= best + TIE_PX
    ]
    return min(tied, key=lambda f: order[f.model])


def corner_shift_px(chosen: Fit, size: tuple[int, int]) -> float:
    """How far the lens moves the image's corners from where a pinhole with the same matrix would
    put them, px: under 2 px the stack can take the matrix alone."""
    w, h = size
    pixels = np.array([[0, 0], [w - 1, 0], [0, h - 1], [w - 1, h - 1]], dtype=np.float64)
    pixels = pixels.reshape(-1, 1, 2)
    if chosen.model == 'equidistant':
        ideal = cv2.fisheye.undistortPoints(pixels, chosen.k, chosen.d, P=chosen.k)
    else:
        ideal = cv2.undistortPoints(pixels, chosen.k, chosen.d, P=chosen.k)
    return float(np.linalg.norm(ideal.reshape(-1, 2) - pixels.reshape(-1, 2), axis=1).max())


def camera_info(chosen: Fit, size: tuple[int, int], name: str) -> dict:
    """Return the fit as camera_calibration's YAML, which camera_info_manager reads."""
    k = chosen.k
    p = np.hstack([k, np.zeros((3, 1))])
    return {
        'image_width': size[0],
        'image_height': size[1],
        'camera_name': name,
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': k.reshape(-1).tolist()},
        'distortion_model': chosen.model,
        'distortion_coefficients': {'rows': 1, 'cols': len(chosen.d), 'data': chosen.d.tolist()},
        'rectification_matrix': {'rows': 3, 'cols': 3, 'data': np.eye(3).reshape(-1).tolist()},
        'projection_matrix': {'rows': 3, 'cols': 4, 'data': p.reshape(-1).tolist()},
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('frames', type=Path)
    parser.add_argument(
        '--square-mm',
        type=float,
        default=30.0,
        help="the board's square, mm (30 on the Zivid ZVD-CB01)",
    )
    parser.add_argument('--camera', required=True, help="the profile's camera name")
    parser.add_argument('--out', type=Path, default=None, help='default: the frames folder')
    args = parser.parse_args()
    out = args.out or args.frames
    board = Board(args.square_mm / 1000.0)
    hits, size, files = detections(args.frames, board)
    fits = [fit(m, hits, size) for m in ('plumb_bob', 'rational_polynomial', 'equidistant')]
    chosen = choose(fits)
    shift = corner_shift_px(chosen, size)
    report = {
        'camera': args.camera,
        'frames_with_board': len(hits),
        'size': size,
        'chosen': chosen.model,
        'corner_shift_px': round(shift, 2),
        'fits': {
            f.model: {
                'rms_px': round(f.rms_px, 4),
                'edge_rms_px': round(f.edge_rms_px, 4),
                'views_kept': len(f.views),
                'k': f.k.round(3).tolist(),
                'd': f.d.round(6).tolist(),
                'view_rms_px': f.view_rms_px,
            }
            for f in fits
            if f is not None
        },
    }
    (out / f'{args.camera}_report.json').write_text(json.dumps(report, indent=2))
    (out / f'{args.camera}.yaml').write_text(yaml.safe_dump(camera_info(chosen, size, args.camera)))
    sample = cv2.imread(str(files[len(files) // 2]))
    if chosen.model == 'equidistant':
        undistorted = cv2.fisheye.undistortImage(sample, chosen.k, chosen.d, Knew=chosen.k)
    else:
        undistorted = cv2.undistort(sample, chosen.k, chosen.d)
    cv2.imwrite(str(out / f'{args.camera}_undistorted.png'), np.hstack([sample, undistorted]))
    for f in fits:
        if f is not None:
            print(
                f'{f.model:20s} rms {f.rms_px:.3f} px, at the edges {f.edge_rms_px:.3f} px, '
                f'{len(f.views)}/{len(hits)} views, fx {f.k[0, 0]:.1f} fy {f.k[1, 1]:.1f} '
                f'cx {f.k[0, 2]:.1f} cy {f.k[1, 2]:.1f}'
            )
    k = chosen.k
    print(
        f'chosen: {chosen.model}; the lens moves the corners {shift:.1f} px '
        f'({"the matrix alone is enough" if shift < 2.0 else "rectify the images"})'
    )
    print('sensor profile (sensors.yaml), this camera:')
    print(f'  fx_px: {(k[0, 0] + k[1, 1]) / 2:.1f}')
    print(
        f'  intrinsics: {{fx: {k[0, 0]:.2f}, fy: {k[1, 1]:.2f}, cx: {k[0, 2]:.2f}, '
        f'cy: {k[1, 2]:.2f}, model: {chosen.model}, '
        f'd: [{", ".join(f"{v:.6f}" for v in chosen.d)}]}}'
    )
    print(f'wrote {out}/{args.camera}.yaml, _report.json and _undistorted.png')


if __name__ == '__main__':
    main()
