"""Writes each ladder's image index (the format NervROS's review reads) for a laptop dataset run, from
the evidence recorder's frames and sidecars and the dataset's camera poses, until the recorder
writes the index itself.

    python3 tests/eval/index_from_run.py data/sim/runs/<run>/ladder_dataset

Writes <dataset>/evidence/<index id>/index.json. Sides come from each view's station role, boxes and
band shares from the simulator's true box projected into the frame, flags from the truth ("lying"
for a ladder with no climbing face), depth from the dataset's view at the same station and
posture (the robot stood still). Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

#: The recorder's camera names and the dataset's.
DATASET_CAMERA = {'front_optical': 'level', 'front_depth': 'realsense'}
DEPTH_FILE = {'level': 'level_lidar_depth.png', 'realsense': 'realsense_depth.png'}
#: The checklist's band heights (review/checklist.toml [bands]), m.
BOTTOM_M = 0.4
TOP_M = 0.4


def matrix(position: list[float], xyzw: list[float]) -> np.ndarray:
    """Return a 4 x 4 transform from a position and a quaternion (x, y, z, w)."""
    x, y, z, w = xyzw
    out = np.eye(4)
    out[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                   [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                   [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    out[:3, 3] = position
    return out


def corners(lad: dict, z0: float, z1: float) -> np.ndarray:
    """Return the true footprint raised from z0 to z1: 8 corners, world, m."""
    fp = lad['footprint']
    c, s = math.cos(math.radians(fp['yaw_deg'])), math.sin(math.radians(fp['yaw_deg']))
    a = np.array([-1, 1, 1, -1]) * fp['length_m'] / 2
    b = np.array([-1, -1, 1, 1]) * fp['width_m'] / 2
    xy = np.asarray(fp['xy']) + np.stack([a * c - b * s, a * s + b * c], axis=1)
    return np.r_[np.c_[xy, np.full(4, z0)], np.c_[xy, np.full(4, z1)]]


def projected(points: np.ndarray, camera_from_world: np.ndarray, k: dict) -> tuple | None:
    """Return the box (u0, v0, u1, v1) of points in front of a camera, unclipped, or None."""
    p = (camera_from_world @ np.c_[points, np.ones(len(points))].T)[:3]
    front = p[2] > 0.05
    if front.sum() < 4:
        return None
    u = k['fx'] * p[0][front] / p[2][front] + k['cx']
    v = k['fy'] * p[1][front] / p[2][front] + k['cy']
    return u.min(), v.min(), u.max(), v.max()


def clipped(box: tuple | None, w: int, h: int) -> tuple | None:
    """Return a box clipped to the image, or None when nothing is left."""
    if box is None:
        return None
    u0, v0, u1, v1 = max(box[0], 0.0), max(box[1], 0.0), min(box[2], w), min(box[3], h)
    return (u0, v0, u1, v1) if u1 > u0 and v1 > v0 else None


def share(box: tuple | None, w: int, h: int) -> float:
    """Return the share of a projected box inside the image, 0 to 1."""
    inside = clipped(box, w, h)
    if box is None or inside is None:
        return 0.0
    full = (box[2] - box[0]) * (box[3] - box[1])
    return float((inside[2] - inside[0]) * (inside[3] - inside[1]) / full) if full > 0 else 0.0


def main() -> None:
    root = Path(sys.argv[1]).resolve()
    truth = {lad['id']: lad for lad in json.loads((root / 'ladders.json').read_text())}
    index_ids = json.loads((root / 'index_ids.json').read_text())
    full = root / 'B_rgbd_plus_rgb_lidar'
    for lad_id, index_id in index_ids.items():
        lad, folder = truth[lad_id], root / 'evidence' / index_id
        views = {(v['station'], v['posture']): v for v in
                 (json.loads(p.read_text()) for p in (full / lad_id).glob('*/view.json'))}
        if not folder.is_dir() or not views:
            continue
        z0, z1 = lad['box_m'][0][2], lad['box_m'][1][2]
        bands = {'bottom': (z0, z0 + BOTTOM_M), 'middle': (z0 + BOTTOM_M, z1 - TOP_M),
                 'top': (z1 - TOP_M, z1)}
        frames, codes, map_from_world = [], [], None
        for sidecar in sorted(folder.glob('[0-9]*.json')):
            s = json.loads(sidecar.read_text())
            view = views.get((s['station'], s['posture']))
            if view is None:
                continue
            cam = view[DATASET_CAMERA[s['camera']]]
            map_from_camera = matrix(s['camera_pose_map']['position'],
                                     s['camera_pose_map']['orientation_xyzw'])
            if map_from_world is None:
                map_from_world = map_from_camera @ np.linalg.inv(np.array(cam['world_from_camera']))
            camera_from_world = np.linalg.inv(map_from_camera) @ map_from_world
            w, h = s['size_px']
            role = view['role']
            depth = full / lad_id / view['view'] / DEPTH_FILE[DATASET_CAMERA[s['camera']]]
            frames.append({
                'id': s['id'], 'file': sidecar.with_suffix('.jpg').name, 'camera': s['camera'],
                'station': s['station'], 'posture': s['posture'],
                'side': 'front' if role == 'top' else role,
                'box_px': clipped(projected(corners(lad, z0, z1), camera_from_world, cam), w, h),
                'bands': {b: share(projected(corners(lad, *z), camera_from_world, cam), w, h)
                          for b, z in bands.items()},
                'sharpness': s['sharpness'],
                'intrinsics': {'fx': cam['fx'], 'fy': cam['fy'], 'cx': cam['cx'], 'cy': cam['cy'],
                               'width': w, 'height': h},
                'camera_pose_map': map_from_camera.tolist(),
                'depth': str(depth.relative_to(folder, walk_up=True)) if depth.exists() else None,
                'depth_scale': 0.001,
                'overview': role == 'top' and s['camera'] == 'front_optical'})
            for c in s.get('codes', []):
                codes.append({'type': c.get('type', ''), 'id': c['id'], 'payload': c['payload'],
                              'readable': c['readable'], 'frame': s['id'],
                              'corners_px': c.get('corners_px'),
                              'position_map': c.get('position_map')})
        centre = (map_from_world @ np.r_[np.asarray(lad['footprint']['xy']), 0.0, 1.0])[:3]
        yaw = math.radians(lad['footprint']['yaw_deg']) + math.atan2(map_from_world[1, 0],
                                                                       map_from_world[0, 0])
        fused = full / lad_id / f'fused_{lad_id}.ply'
        index = {'object': index_id, 'type_hint': '',
                 'pose': [centre[0], centre[1], (z0 + z1) / 2, yaw],
                 'size': [lad['footprint']['length_m'], lad['footprint']['width_m'], z1 - z0],
                 'flags': ['lying'] if lad.get('face_deg') is None else [],
                 'model': str(fused.relative_to(folder, walk_up=True)) if fused.exists() else None,
                 'frames': frames, 'codes': codes}
        (folder / 'index.json').write_text(json.dumps(index, indent=1))
        print(f'{index_id} ({lad_id}): {len(frames)} frames, {len(codes)} codes')


if __name__ == '__main__':
    main()
