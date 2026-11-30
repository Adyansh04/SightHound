"""Turns one view of the ladder dataset into a coloured point cloud in the world frame.

    python3 backproject.py <view folder> [--mask] [--out points.ply]

Reads rgb.jpg (or realsense_rgb.jpg), the depth image next to it (depth.png, lidar_depth.png or
realsense_depth.png; 16-bit millimetres) and camera.json (intrinsics and world_from_camera), and
writes a binary PLY of the pixels with depth, coloured by the image; --mask keeps only the
ladder's (mask.png). Needs numpy and OpenCV (pip install numpy opencv-python).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def first(folder: Path, names: tuple[str, ...]) -> Path:
    """Return the first of these files that exists in the folder."""
    for name in names:
        if (folder / name).exists():
            return folder / name
    raise SystemExit(f'none of {names} in {folder}')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('view', type=Path, help='a view folder of the dataset')
    parser.add_argument('--mask', action='store_true', help="keep only the ladder's pixels")
    parser.add_argument('--out', type=Path, default=Path('points.ply'))
    args = parser.parse_args()
    cam = json.loads(first(args.view, ('camera.json', 'realsense_camera.json')).read_text())
    rgb = cv2.imread(str(first(args.view, ('rgb.jpg', 'realsense_rgb.jpg'))))[:, :, ::-1]
    depth = cv2.imread(
        str(first(args.view, ('depth.png', 'lidar_depth.png', 'realsense_depth.png'))),
        cv2.IMREAD_UNCHANGED,
    )
    keep = depth > 0
    if args.mask:
        keep &= cv2.imread(str(first(args.view, ('mask.png', 'realsense_mask.png'))), 0) > 0
    v, u = np.nonzero(keep)
    z = depth[v, u].astype(np.float64) / 1000.0
    cam_points = np.c_[
        (u - cam['cx']) * z / cam['fx'], (v - cam['cy']) * z / cam['fy'], z, np.ones_like(z)
    ]
    world = (np.array(cam['world_from_camera']) @ cam_points.T).T[:, :3]
    colour = rgb[v, u]
    data = np.empty(
        len(world),
        dtype=[
            ('x', '<f4'),
            ('y', '<f4'),
            ('z', '<f4'),
            ('red', 'u1'),
            ('green', 'u1'),
            ('blue', 'u1'),
        ],
    )
    data['x'], data['y'], data['z'] = world.T
    data['red'], data['green'], data['blue'] = colour.T
    header = (
        f'ply\nformat binary_little_endian 1.0\nelement vertex {len(world)}\n'
        'property float x\nproperty float y\nproperty float z\nproperty uchar red\n'
        'property uchar green\nproperty uchar blue\nend_header\n'
    )
    args.out.write_bytes(header.encode() + data.tobytes())
    print(f'{len(world)} points -> {args.out}')


if __name__ == '__main__':
    main()
