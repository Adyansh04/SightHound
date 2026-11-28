"""Saves frames of the calibration board (board.py) from a camera topic for calibrate.py, headless: a
frame is kept when the board is found, sharp, held still and shows something new (a part of the
image no kept frame covered yet, or a new place, size or tilt of the board). Prints the coverage
after each frame kept, so the person holding the board sees where it is still missing.

    python3 tests/robot/calibration/capture_frames.py /camera/front_optical/color/image_raw \\
        data/calibration/front_optical [--count 50]

Python: a calibration tool (rclpy beside OpenCV), not part of the running stack.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from board import Board, Detection  # noqa: E402

#: The coverage grid over the image, cells across and down.
GRID = (8, 6)
#: A frame counts as still when the board moved less than this since the last frame, px.
STILL_PX = 0.7
#: Variance of the Laplacian over the board below this is a blurred frame.
MIN_SHARPNESS = 40.0
#: Seconds between two kept frames at least, so each is a separate pose.
MIN_GAP_S = 0.8


def to_gray(msg: Image) -> np.ndarray | None:
    """Return a ROS image as uint8 grey, or None for an encoding this tool does not read."""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        rows = data.reshape(msg.height, msg.step)[:, : msg.width * 3].reshape(msg.height,
                                                                            msg.width, 3)
        code = cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
        return cv2.cvtColor(rows, code)
    if msg.encoding == 'mono8':
        return data.reshape(msg.height, msg.step)[:, : msg.width].copy()
    return None


class Capture(Node):
    """Keeps the frames worth calibrating on.

    Args:
        topic: The camera's image topic.
        out: Where the frames go (PNG).
        count: Frames to keep before stopping.
    """

    def __init__(self, topic: str, out: Path, count: int) -> None:
        super().__init__('calibration_capture')
        self.out, self.count = out, count
        self.board = Board()
        self.previous: Detection | None = None
        self.covered = np.zeros(GRID[::-1], dtype=bool)
        self.poses: set[tuple[int, int, int, int]] = set()
        self.kept, self.last_kept_s, self.busy = 0, 0.0, False
        out.mkdir(parents=True, exist_ok=True)
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'Waiting for {topic}; hold the board still in each place')

    def on_image(self, msg: Image) -> None:
        if self.busy or self.kept >= self.count:
            return
        self.busy = True
        try:
            self.consider(msg)
        finally:
            self.busy = False

    def consider(self, msg: Image) -> None:
        gray = to_gray(msg)
        if gray is None:
            self.get_logger().error(f'Encoding {msg.encoding} is not read by this tool')
            return
        found = self.board.detect(gray, min_corners=0)
        previous, self.previous = self.previous, found
        if found is None or previous is None or time.monotonic() - self.last_kept_s < MIN_GAP_S:
            return
        common, a, b = np.intersect1d(found.ids, previous.ids, return_indices=True)
        if len(common) < 8:
            return
        motion = np.linalg.norm(found.image_points[a] - previous.image_points[b], axis=1).mean()
        x0, y0 = found.image_points.min(0).astype(int)
        x1, y1 = found.image_points.max(0).astype(int)
        sharpness = cv2.Laplacian(gray[y0:y1 + 1, x0:x1 + 1], cv2.CV_64F).var()
        if motion > STILL_PX or sharpness < MIN_SHARPNESS:
            return
        h, w = gray.shape
        cells = np.unique(
            (np.minimum(found.image_points[:, 1] / h * GRID[1], GRID[1] - 1)).astype(int)
            * GRID[0]
            + np.minimum(found.image_points[:, 0] / w * GRID[0], GRID[0] - 1).astype(int))
        new_cells = (~self.covered.reshape(-1)[cells]).sum()
        pose = self.pose_bucket(found, w, h)
        if new_cells < 3 and pose in self.poses:
            return
        self.covered.reshape(-1)[cells] = True
        self.poses.add(pose)
        self.kept += 1
        self.last_kept_s = time.monotonic()
        cv2.imwrite(str(self.out / f'{self.kept:03d}.png'), gray)
        self.report()

    @staticmethod
    def pose_bucket(found: Detection, w: int, h: int) -> tuple[int, int, int, int]:
        """Return a coarse place, size and tilt of the board in the image."""
        centre = found.image_points.mean(0)
        x_bin, y_bin = int(centre[0] / w * 3), int(centre[1] / h * 3)
        span = np.ptp(found.image_points, axis=0)
        size_bin = int(np.clip(np.sqrt(span[0] * span[1] / (w * h)) * 4, 0, 3))
        # The board's corners spread unevenly in x and y as it tilts: their ratio, coarsely.
        board_span = np.ptp(found.object_points[:, :2], axis=0)
        aspect = (span[0] / max(span[1], 1.0)) / (board_span[0] / max(board_span[1], 1e-6))
        tilt_bin = int(np.clip(np.log2(max(aspect, 1e-3)) * 2 + 2, 0, 4))
        return x_bin, y_bin, size_bin, tilt_bin

    def report(self) -> None:
        rows = '\n'.join('    ' + ''.join('#' if c else '.' for c in row) for row in self.covered)
        print(f'kept {self.kept}/{self.count}, image cells covered {self.covered.sum()}/'
              f'{self.covered.size} (. still missing):\n{rows}', flush=True)
        if self.kept >= self.count:
            print(f'done: {self.count} frames in {self.out}', flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('topic')
    parser.add_argument('out', type=Path)
    parser.add_argument('--count', type=int, default=50)
    args = parser.parse_args()
    rclpy.init()
    node = Capture(args.topic, args.out, args.count)
    try:
        while rclpy.ok() and node.kept < node.count:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        print(f'stopped: {node.kept} frames in {args.out}', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
