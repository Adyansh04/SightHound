"""Saves frames of the calibration board (board.py) from a camera topic for calibrate.py: a frame
is kept when the board is found, sharp, held still and shows something new (a part of the image
no kept frame covered yet, or a new place, size or tilt of the board). A web page shows the live
image with the board's corners and the image cells covered, what to do next and the frames kept;
the camera's stream, its camera_info and TF go into a bag beside the frames, in case they are
needed later. Ctrl-C ends both.

    python3 tests/robot/calibration/capture_frames.py /camera/front_optical/color/image_raw \\
        data/calibration/front_optical [--count 50] [--port 8090] [--no-bag]

Open http://<robot>:8090 on the laptop (the Orin on the cable: http://192.168.123.222:8090).
Python: a calibration tool (rclpy beside OpenCV), not part of the running stack.
"""

from __future__ import annotations

import argparse
import json
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from board import INNER, Board, Detection  # noqa: E402

#: The coverage grid over the image, cells across and down.
GRID = (8, 6)
#: A frame counts as still when the board moved less than this since the last detection, px. A
#: hand-held board drifts 1 to 2 px between two detections on the Orin (0.3 s apart); the
#: sharpness test still rejects motion blur.
STILL_PX = 2.0
#: Variance of the Laplacian over the board below this is a blurred frame.
MIN_SHARPNESS = 40.0
#: Seconds between two kept frames at least, so each is a separate pose.
MIN_GAP_S = 0.8
#: The page, served at /.
PAGE = Path(__file__).resolve().parent / 'page.html'
#: The live view's rate at most, Hz: enough to aim the board, and JPEG costs CPU on the Orin.
VIEW_HZ = 5.0
#: The parts of the image the page names when they still lack a kept frame: grid rows and columns.
ROWS = {'top': range(0, 2), 'middle': range(2, 4), 'bottom': range(4, 6)}
COLUMNS = {'left': range(0, 3), 'centre': range(3, 5), 'right': range(5, 8)}


def to_bgr(msg: Image) -> np.ndarray | None:
    """Return a ROS image as uint8 BGR, or None for an encoding this tool does not read."""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        rows = data.reshape(msg.height, msg.step)[:, : msg.width * 3].reshape(
            msg.height, msg.width, 3
        )
        return cv2.cvtColor(rows, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else rows.copy()
    if msg.encoding == 'mono8':
        return cv2.cvtColor(data.reshape(msg.height, msg.step)[:, : msg.width], cv2.COLOR_GRAY2BGR)
    return None


def missing_parts(covered: np.ndarray) -> list[str]:
    """Return the parts of the image (top left ... bottom right) a kept frame has not covered."""
    return [
        ('centre' if (r, c) == ('middle', 'centre') else f'{r} {c}')
        for r, rows in ROWS.items()
        for c, columns in COLUMNS.items()
        if not covered[np.ix_(list(rows), list(columns))].all()
    ]


class View:
    """What the page shows, shared between the capture and the page's server threads.

    Args:
        topic: The camera's image topic, for the page's title.
        count: Frames the capture keeps.
    """

    def __init__(self, topic: str, count: int) -> None:
        #: Guards jpeg, seq and status.
        self.lock = threading.Lock()
        self.jpeg, self.seq = b'', 0
        self.status = {
            'topic': topic,
            'count': count,
            'kept': 0,
            'state': 'Waiting for images',
            'covered': [],
            'missing': [],
            'poses': 0,
            'done': False,
            'next': '',
            'bag': '',
        }

    def show(self, jpeg: bytes | None = None, **status) -> None:
        """Replace the live frame (when given) and update the status."""
        with self.lock:
            if jpeg is not None:
                self.jpeg, self.seq = jpeg, self.seq + 1
            self.status.update(status)

    def frame(self) -> tuple[int, bytes]:
        """Return the live frame's number and JPEG."""
        with self.lock:
            return self.seq, self.jpeg

    def snapshot(self) -> dict:
        """Return a copy of the status."""
        with self.lock:
            return dict(self.status)


class Page(BaseHTTPRequestHandler):
    """The page (/), its status (/status), the live view (/stream, MJPEG) and one frame
    (/frame.jpg)."""

    def do_GET(self) -> None:  # noqa: N802 (http.server's name)
        view = self.server.view
        if self.path == '/':
            self.reply(PAGE.read_bytes(), 'text/html; charset=utf-8')
        elif self.path == '/status':
            self.reply(json.dumps(view.snapshot()).encode(), 'application/json')
        elif self.path == '/frame.jpg':
            self.reply(view.frame()[1], 'image/jpeg')
        elif self.path == '/stream':
            self.stream(view)
        else:
            self.send_error(404)

    def reply(self, body: bytes, kind: str) -> None:
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def stream(self, view: View) -> None:
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        seen = -1
        try:
            while not self.server.closing.is_set():
                seq, jpeg = view.frame()
                if seq != seen and jpeg:
                    self.wfile.write(
                        b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                        + str(len(jpeg)).encode()
                        + b'\r\n\r\n'
                        + jpeg
                        + b'\r\n'
                    )
                    seen = seq
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError):
            pass  # the browser closed the page

    def log_message(self, fmt: str, *args) -> None:  # noqa: ARG002 (quiet: the terminal reports)
        return


def serve(view: View, port: int) -> ThreadingHTTPServer:
    """Start the page on every interface at ``port`` (0: any free port); return its server."""
    server = ThreadingHTTPServer(('0.0.0.0', port), Page)
    server.view = view
    server.closing = threading.Event()
    # A daemon thread: a browser left open on the stream must not keep the tool from exiting.
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


class Capture(Node):
    """Keeps the frames worth calibrating on.

    Args:
        topic: The camera's image topic.
        out: Where the frames go (PNG).
        count: Frames to keep before stopping.
        view: The page's state, or None without a page.
    """

    def __init__(self, topic: str, out: Path, count: int, view: View | None = None) -> None:
        super().__init__('calibration_capture')
        self.out, self.count, self.view = out, count, view
        self.board = Board()
        self.previous: Detection | None = None
        self.covered = np.zeros(GRID[::-1], dtype=bool)
        self.poses: set[tuple[int, int, int, int]] = set()
        self.kept, self.last_kept_s, self.last_view_s, self.busy = 0, 0.0, 0.0, False
        out.mkdir(parents=True, exist_ok=True)
        self.resume()
        # Only the newest image: a detection takes about 0.3 s on the Orin, and a queue of older
        # images would put the page seconds behind the board.
        newest = QoSProfile(
            depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT
        )
        self.create_subscription(Image, topic, self.on_image, newest)
        self.get_logger().info(f'Waiting for {topic}; hold the board still in each place')

    def resume(self) -> None:
        """Count the frames an earlier run kept in the output folder again, cells and poses too."""
        for path in sorted(self.out.glob('[0-9][0-9][0-9].png')):
            gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            found = self.board.detect(gray) if gray is not None else None
            if found is not None:
                h, w = gray.shape
                self.covered.reshape(-1)[self.cells(found, w, h)] = True
                self.poses.add(self.pose_bucket(found, w, h))
            self.kept += 1
        if self.kept:
            self.get_logger().info(f'Resumed with the {self.kept} frames already in {self.out}')

    def on_image(self, msg: Image) -> None:
        if self.busy:
            return
        self.busy = True
        try:
            self.consider(msg)
        finally:
            self.busy = False

    def consider(self, msg: Image) -> None:
        bgr = to_bgr(msg)
        if bgr is None:
            self.get_logger().error(f'Encoding {msg.encoding} is not read by this tool')
            return
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        found = self.board.detect(gray) if self.kept < self.count else None
        previous, self.previous = self.previous, found
        before = self.kept
        state = self.judge(gray, found, previous) if self.kept < self.count else 'Done'
        self.show(bgr, found, state, kept_now=self.kept > before)

    def judge(self, gray: np.ndarray, found: Detection | None, previous: Detection | None) -> str:
        """Keep the frame if it is worth it; return what the page says about it."""
        if found is None:
            return 'Board not found: bring the whole board into view'
        if previous is None:
            return 'Board found: hold it still'
        if time.monotonic() - self.last_kept_s < MIN_GAP_S:
            return f'Kept frame {self.kept}: move on to the next place'
        common, a, b = np.intersect1d(found.ids, previous.ids, return_indices=True)
        if len(common) < 8:
            return 'Board found: hold it still'
        motion = np.linalg.norm(found.image_points[a] - previous.image_points[b], axis=1).mean()
        if motion > STILL_PX:
            return 'Moving: hold the board still'
        x0, y0 = found.image_points.min(0).astype(int)
        x1, y1 = found.image_points.max(0).astype(int)
        if cv2.Laplacian(gray[y0 : y1 + 1, x0 : x1 + 1], cv2.CV_64F).var() < MIN_SHARPNESS:
            return 'Blurred: hold it still, or add light'
        h, w = gray.shape
        cells = self.cells(found, w, h)
        new_cells = (~self.covered.reshape(-1)[cells]).sum()
        pose = self.pose_bucket(found, w, h)
        # One new cell is worth a frame: the last ones, at the image's edges, come one at a time.
        if new_cells == 0 and pose in self.poses:
            return 'Nothing new here: move to a missing part of the image, or tilt the board'
        self.covered.reshape(-1)[cells] = True
        self.poses.add(pose)
        self.kept += 1
        self.last_kept_s = time.monotonic()
        cv2.imwrite(str(self.out / f'{self.kept:03d}.png'), gray)
        self.report()
        return f'Kept frame {self.kept}'

    def show(self, bgr: np.ndarray, found: Detection | None, state: str, kept_now: bool) -> None:
        """Draw the coverage and the board on the frame and hand both to the page."""
        if self.view is None:
            return
        now = time.monotonic()
        status = {
            'kept': self.kept,
            'state': state,
            'covered': self.covered.tolist(),
            'missing': missing_parts(self.covered),
            'poses': len(self.poses),
            'done': self.kept >= self.count,
        }
        if not kept_now and now - self.last_view_s < 1.0 / VIEW_HZ:
            self.view.show(**status)
            return
        self.last_view_s = now
        h, w = bgr.shape[:2]
        tint = bgr.copy()
        for r, c in zip(*np.nonzero(self.covered), strict=True):
            cv2.rectangle(
                tint,
                (c * w // GRID[0], r * h // GRID[1]),
                ((c + 1) * w // GRID[0], (r + 1) * h // GRID[1]),
                (0, 200, 0),
                -1,
            )
        image = cv2.addWeighted(tint, 0.3, bgr, 0.7, 0.0)
        for c in range(1, GRID[0]):
            cv2.line(image, (c * w // GRID[0], 0), (c * w // GRID[0], h), (255, 255, 255), 1)
        for r in range(1, GRID[1]):
            cv2.line(image, (0, r * h // GRID[1]), (w, r * h // GRID[1]), (255, 255, 255), 1)
        if found is not None:
            cv2.drawChessboardCorners(image, INNER, found.image_points.reshape(-1, 1, 2), True)
        ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 75])
        self.view.show(jpeg.tobytes() if ok else None, **status)

    @staticmethod
    def cells(found: Detection, w: int, h: int) -> np.ndarray:
        """Return the coverage grid's cells (row-major indices) that the board's corners fall in."""
        rows = np.minimum(found.image_points[:, 1] / h * GRID[1], GRID[1] - 1).astype(int)
        columns = np.minimum(found.image_points[:, 0] / w * GRID[0], GRID[0] - 1).astype(int)
        return np.unique(rows * GRID[0] + columns)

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
        print(
            f'kept {self.kept}/{self.count}, image cells covered {self.covered.sum()}/'
            f'{self.covered.size} (. still missing):\n{rows}',
            flush=True,
        )
        if self.kept >= self.count:
            print(f'done: {self.count} frames in {self.out}', flush=True)


def record(node: Node, topic: str, out: Path) -> tuple[subprocess.Popen, Path] | None:
    """Start recording the camera beside the frames, with its camera_info and TF.

    The camera's JPEG stream (image_transport's compressed, about 3 MB/s) when the graph has one,
    else its raw images (about 41 MB/s at 1280 x 720 and 15 Hz).

    Returns:
        The recorder and its bag, or None when there is no ros2 command.
    """
    names: list[str] = []
    end = time.monotonic() + 3.0
    while time.monotonic() < end and topic not in names:
        rclpy.spin_once(node, timeout_sec=0.2)
        names = [n for n, _ in node.get_topic_names_and_types()]
    namespace = topic.rsplit('/', 2)[0]
    # gscam's image_transport names its JPEG stream after its own topic, before the remap.
    compressed = [
        n for n in (f'{topic}/compressed', f'{namespace}/camera/image_raw/compressed') if n in names
    ]
    image = compressed[0] if compressed else topic
    topics = [image, f'{namespace}/color/camera_info', '/tf', '/tf_static']
    bag = out / time.strftime('bag_%Y%m%d_%H%M%S')
    try:
        # A session of its own: the terminal's Ctrl-C reaches only this tool, which then stops
        # the recorder with SIGINT so it closes the bag cleanly.
        process = subprocess.Popen(
            ['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(bag), *topics],
            start_new_session=True,
            stdout=subprocess.DEVNULL,
        )
    except FileNotFoundError:
        node.get_logger().error('No ros2 command: no bag')
        return None
    node.get_logger().info(f'Recording {", ".join(topics)} to {bag}')
    return process, bag


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('topic')
    parser.add_argument('out', type=Path)
    parser.add_argument('--count', type=int, default=50)
    parser.add_argument('--port', type=int, default=8090, help='the page; 0 for none')
    parser.add_argument('--no-bag', action='store_true', help='record nothing but the frames')
    args = parser.parse_args()
    rclpy.init()
    view = View(args.topic, args.count) if args.port else None
    node = Capture(args.topic, args.out, args.count, view)
    server = serve(view, args.port) if view else None
    recorder = None if args.no_bag else record(node, args.topic, args.out)
    if view:
        camera = args.topic.split('/')[2] if args.topic.count('/') > 2 else 'camera'
        view.show(
            next=f'python3 tests/robot/calibration/calibrate.py {args.out} --camera {camera}',
            bag=str(recorder[1]) if recorder else 'none',
        )
        print(f'Page: http://<this computer>:{server.server_address[1]}', flush=True)
    # A lost ssh session or a kill ends the tool as Ctrl-C does: the recorder, in a session of
    # its own, would otherwise go on recording.
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.default_int_handler)
    try:
        # With a page the tool runs until Ctrl-C, so the page still shows the result when done.
        while rclpy.ok() and (view is not None or node.kept < node.count):
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        print(f'stopped: {node.kept} frames in {args.out}', flush=True)
    finally:
        if recorder:
            recorder[0].send_signal(signal.SIGINT)
            recorder[0].wait(timeout=20)
            print(f'bag: {recorder[1]}', flush=True)
        if server:
            server.closing.set()
            server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
