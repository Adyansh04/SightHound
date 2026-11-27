"""A ladder's size and point cloud from the snapshots taken around it, or from the lidar in a bag:
every depth snapshot (or every few lidar scans) taken into one frame through its pose, the points
within a radius of the ladder kept, the floor found under them, and the ladder's height and
footprint measured. The coloured cloud goes to a PLY file that Blender opens, beside the ladder's
model. The front depth camera looks down and sees a ladder's lower part only; the lidar sees all of
it.

    ros2 run sighthound_dataset ladder_cloud <session>/snapshots --at 5.0 -0.1 --out l8.ply
    ros2 run sighthound_dataset ladder_cloud <session>/bag --at 5.0 -0.1 --out l8_lidar.ply

Without ``--at``, the ladder is where the first snapshot's depth camera looks: the middle of its
image (snapshots only). Python because it is offline dataset tooling.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def quat_matrix(q: list[float]) -> np.ndarray:
    """Return the rotation matrix of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def back_project(
    depth_mm: np.ndarray, k: list[float], step: int = 2
) -> tuple[np.ndarray, np.ndarray]:
    """Return the optical-frame points (m) of every ``step``-th valid depth pixel, and their pixels.

    ``k`` is the camera info's row-major 3 x 3 matrix.
    """
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    v, u = np.mgrid[0 : depth_mm.shape[0] : step, 0 : depth_mm.shape[1] : step]
    z = depth_mm[v, u].astype(np.float64) / 1000.0
    ok = z > 0
    u, v, z = u[ok], v[ok], z[ok]
    return np.c_[(u - cx) * z / fx, (v - cy) * z / fy, z], np.c_[u, v]


def snapshot_points(folder: Path, frame: str) -> list[tuple[np.ndarray, np.ndarray]]:
    """Return each depth camera's points in ``frame`` (m) and their colours (RGB) of a snapshot."""
    meta = json.loads((folder / 'meta.json').read_text())
    out = []
    for camera in meta['cameras'].values():
        if (
            'depth' not in camera
            or frame not in camera.get('pose', {})
            or 'intrinsics' not in camera
        ):
            continue
        depth = cv2.imread(str(folder / camera['depth']), cv2.IMREAD_UNCHANGED)
        colour = cv2.imread(str(folder / camera['colour']), cv2.IMREAD_COLOR)
        if depth is None or colour is None:
            continue
        optical, pixels = back_project(depth, camera['intrinsics']['k'])
        pose = camera['pose'][frame]
        world = optical @ quat_matrix(pose['quat_xyzw']).T + np.asarray(pose['xyz_m'])
        rgb = colour[pixels[:, 1], pixels[:, 0], ::-1]
        out.append((world, rgb))
    return out


def measure(points: np.ndarray) -> dict:
    """Return a ladder's size from its points (m): the floor under it, its height above the floor,
    its footprint's length and width along their own axes."""
    floor = float(np.percentile(points[:, 2], 1))
    above = points[points[:, 2] > floor + 0.02]
    if len(above) < 20:
        return {'floor_z_m': floor, 'points': int(len(above))}
    xy = above[:, :2] - above[:, :2].mean(axis=0)
    _, _, axes = np.linalg.svd(xy, full_matrices=False)
    along = xy @ axes.T
    extent = np.percentile(along, 99, axis=0) - np.percentile(along, 1, axis=0)
    return {
        'floor_z_m': floor,
        'height_m': float(np.percentile(above[:, 2], 99.5) - floor),
        'length_m': float(extent[0]),
        'width_m': float(extent[1]),
        'points': int(len(above)),
    }


def voxel(points: np.ndarray, colours: np.ndarray, size_m: float) -> tuple[np.ndarray, np.ndarray]:
    """Return one point per voxel of ``size_m``: the first of each."""
    keys = np.floor(points / size_m).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[first], colours[first]


def write_ply(path: Path, points: np.ndarray, colours: np.ndarray) -> None:
    """Write a binary little-endian PLY of coloured points."""
    header = (
        'ply\nformat binary_little_endian 1.0\n'
        f'element vertex {len(points)}\n'
        'property float x\nproperty float y\nproperty float z\n'
        'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'
    )
    rows = np.zeros(len(points), dtype=[('p', '<f4', 3), ('c', 'u1', 3)])
    rows['p'], rows['c'] = points, colours
    path.write_bytes(header.encode() + rows.tobytes())


def matrix(xyz: list[float], quat: list[float]) -> np.ndarray:
    """Return the 4 x 4 transform of a translation (m) and a quaternion (x, y, z, w)."""
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = quat_matrix(quat), xyz
    return m


class Tree:
    """A bag's transforms: static edges once, moving edges by time, each child to its parent."""

    def __init__(self) -> None:
        self.static: dict[str, tuple[str, np.ndarray]] = {}
        self.moving: dict[str, tuple[str, list[float], list[np.ndarray]]] = {}

    def add(self, tf, static: bool) -> None:
        t, r = tf.transform.translation, tf.transform.rotation
        m = matrix([t.x, t.y, t.z], [r.x, r.y, r.z, r.w])
        if static:
            self.static[tf.child_frame_id] = (tf.header.frame_id, m)
            return
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        parent, times, mats = self.moving.setdefault(
            tf.child_frame_id, (tf.header.frame_id, [], [])
        )
        times.append(stamp)
        mats.append(m)

    def edge(self, child: str, stamp: float, slack_s: float) -> tuple[str, np.ndarray] | None:
        """Return a frame's parent and the transform to it, the moving one nearest ``stamp``."""
        if child in self.static:
            return self.static[child]
        if child not in self.moving:
            return None
        parent, times, mats = self.moving[child]
        i = int(np.argmin(np.abs(np.asarray(times) - stamp)))
        return (parent, mats[i]) if abs(times[i] - stamp) <= slack_s else None

    def to(self, target: str, frame: str, stamp: float, slack_s: float = 0.1) -> np.ndarray | None:
        """Return the transform from ``frame`` into ``target`` at ``stamp``; None without a path."""
        chain, at = np.eye(4), frame
        for _ in range(32):
            if at == target:
                return chain
            step = self.edge(at, stamp, slack_s)
            if step is None:
                return None
            at, chain = step[0], step[1] @ chain
        return None


def bag_points(
    bag: Path, frame: str, topic: str, every: int
) -> list[tuple[np.ndarray, np.ndarray]]:
    """Return every ``every``-th lidar scan of a bag in ``frame`` (m), grey by its intensity."""
    import rosbag2_py  # noqa: PLC0415 (only the bag mode needs ROS)
    from rclpy.serialization import deserialize_message  # noqa: PLC0415
    from rosidl_runtime_py.utilities import get_message  # noqa: PLC0415

    from sighthound_dataset.bag_report import cloud_points  # noqa: PLC0415

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise SystemExit(f'{bag} has no {topic}: {sorted(types)}')
    tree, scans, count = Tree(), [], 0
    while reader.has_next():
        name, data, _ = reader.read_next()
        if name in ('/tf', '/tf_static'):
            for tf in deserialize_message(data, types[name]).transforms:
                tree.add(tf, name == '/tf_static')
        elif name == topic:
            count += 1
            if count % every == 0:
                msg = deserialize_message(data, types[name])
                scans.append(
                    (
                        msg.header.frame_id,
                        msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                        cloud_points(msg),
                    )
                )
    out = []
    for cloud_frame, stamp, xyz in scans:
        m = tree.to(frame, cloud_frame, stamp)
        if m is None or not len(xyz):
            continue
        world = xyz.astype(np.float64) @ m[:3, :3].T + m[:3, 3]
        out.append((world, np.full((len(world), 3), 200, np.uint8)))
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument(
        'source', type=Path, help='a snapshots folder (001, 002, ...) or a bag folder'
    )
    parser.add_argument(
        '--at',
        type=float,
        nargs=2,
        metavar=('X', 'Y'),
        help='the ladder in the frame, m; else where the first snapshot looks',
    )
    parser.add_argument('--radius', type=float, default=1.0, help='kept around it, m (1.0)')
    parser.add_argument('--frame', default='odom', help='the frame to merge in (odom)')
    parser.add_argument('--topic', default='/lidar/points', help="a bag's lidar topic")
    parser.add_argument('--every', type=int, default=5, help="a bag's every n-th scan (5)")
    parser.add_argument('--out', type=Path, help='the PLY file (ladder.ply beside the source)')
    args = parser.parse_args()
    if (args.source / 'metadata.yaml').exists():
        if args.at is None:
            parser.error('a bag needs --at X Y')
        clouds = bag_points(args.source, args.frame, args.topic, args.every)
        what = f'{len(clouds)} lidar scans'
    else:
        folders = sorted(
            p for p in args.source.glob('[0-9][0-9][0-9]') if (p / 'meta.json').exists()
        )
        clouds = [c for f in folders for c in snapshot_points(f, args.frame)]
        what = f'{len(folders)} snapshots, {len(clouds)} depth images'
    if not clouds:
        parser.error(f'nothing in {args.source} has a pose in {args.frame}')
    if args.at is None:
        first = clouds[0][0]
        centre = np.median(
            first[np.argsort(np.linalg.norm(first[:, :2] - first[:, :2].mean(0), axis=1))[:500]],
            axis=0,
        )
        at = centre[:2]
    else:
        at = np.asarray(args.at)
    points = np.vstack([c[0] for c in clouds])
    colours = np.vstack([c[1] for c in clouds])
    near = np.linalg.norm(points[:, :2] - at, axis=1) < args.radius
    points, colours = voxel(points[near], colours[near], 0.01)
    size = measure(points)
    out = args.out or args.source.parent / f'ladder_{args.source.name}.ply'
    write_ply(out, points, colours)
    print(
        json.dumps(
            {'at_m': [float(v) for v in at], 'from': what, **size, 'ply': str(out)}, indent=1
        )
    )
