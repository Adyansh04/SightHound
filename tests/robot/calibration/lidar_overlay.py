"""Draws the lidar's points on a camera's image with the camera's calibration and the TF between
them, to check both by eye: edges of walls, columns and ladders in the cloud must fall on the
same edges in the image. Saves a few overlays, coloured by range, and prints how many points land
inside the image.

    python3 tests/robot/calibration/lidar_overlay.py /camera/front_optical/color/image_raw \\
        data/calibration/front_optical_overlay [--cloud /scan_cloud] [--count 5]

Python: a calibration check (rclpy, tf2 and OpenCV), not part of the running stack.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))
from capture_frames import to_bgr  # noqa: E402


def quat2mat(wxyz: list[float]) -> np.ndarray:
    """Return the rotation matrix of a unit quaternion given as (w, x, y, z)."""
    w, x, y, z = wxyz
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class Overlay(Node):
    """Projects each new cloud into the newest image and saves the drawing.

    Args:
        image_topic: The camera's image topic; its camera_info is beside it.
        cloud_topic: The lidar's cloud.
        out: Where the overlays go.
        count: Overlays to save before stopping.
    """

    def __init__(self, image_topic: str, cloud_topic: str, out: Path, count: int) -> None:
        super().__init__('lidar_overlay')
        self.out, self.count, self.saved = out, count, 0
        self.image: Image | None = None
        self.info: CameraInfo | None = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        out.mkdir(parents=True, exist_ok=True)
        info_topic = image_topic.rsplit('/', 1)[0] + '/camera_info'
        self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, cloud_topic, self.on_cloud, qos_profile_sensor_data)

    def on_image(self, msg: Image) -> None:
        self.image = msg

    def on_info(self, msg: CameraInfo) -> None:
        self.info = msg

    def on_cloud(self, cloud: PointCloud2) -> None:
        if self.image is None or self.info is None or self.saved >= self.count:
            return
        try:
            t = self.tf.lookup_transform(
                self.image.header.frame_id,
                cloud.header.frame_id,
                Time.from_msg(cloud.header.stamp),
                Duration(seconds=0.2),
            )
        except Exception as error:  # noqa: BLE001  any TF failure: wait for the next cloud
            self.get_logger().warn(f'No TF to the camera: {error}')
            return
        xyz = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        q = t.transform.rotation
        rotation = quat2mat([q.w, q.x, q.y, q.z])
        shift = np.array(
            [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
        )
        points = xyz.astype(np.float64) @ rotation.T + shift
        points = points[points[:, 2] > 0.2]  # in front of the camera
        k = np.array(self.info.k).reshape(3, 3)
        d = np.array(self.info.d, dtype=np.float64)
        zero = np.zeros(3)
        if self.info.distortion_model == 'equidistant':
            pixels, _ = cv2.fisheye.projectPoints(points.reshape(-1, 1, 3), zero, zero, k, d)
        else:
            pixels, _ = cv2.projectPoints(points.reshape(-1, 1, 3), zero, zero, k, d)
        pixels = pixels.reshape(-1, 2)
        w, h = self.info.width, self.info.height
        inside = (pixels[:, 0] >= 0) & (pixels[:, 0] < w) & (pixels[:, 1] >= 0) & (pixels[:, 1] < h)
        bgr = to_bgr(self.image)
        if bgr is None:
            return
        # A grey image under the points, so their range colours stand out.
        canvas = cv2.cvtColor(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
        ranges = np.linalg.norm(points[inside], axis=1)
        colours = cv2.applyColorMap(
            np.clip(ranges / 8.0 * 255, 0, 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_JET
        ).reshape(-1, 3)
        for (u, v), colour in zip(pixels[inside].astype(int), colours, strict=True):
            cv2.circle(canvas, (int(u), int(v)), 2, tuple(int(c) for c in colour), -1)
        self.saved += 1
        cv2.imwrite(str(self.out / f'overlay_{self.saved:02d}.png'), canvas)
        print(
            f'overlay {self.saved}/{self.count}: {inside.sum()} of {len(points)} points in view',
            flush=True,
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('image_topic')
    parser.add_argument('out', type=Path)
    parser.add_argument('--cloud', default='/scan_cloud')
    parser.add_argument('--count', type=int, default=5)
    args = parser.parse_args()
    rclpy.init()
    node = Overlay(args.image_topic, args.cloud, args.out, args.count)
    while rclpy.ok() and node.saved < node.count:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
