"""Records a simulation run for review: the simulator's chase camera (/sim/follow/color/image_raw,
or the frames the simulator saved itself in <out>/follow_frames) beside RViz
(tests/sim/record.rviz, drawn under Xvfb), side by side in <out>/video.mp4, both on wall time,
and the chase camera alone on simulation time in <out>/isaac.mp4. tests/sim/run.sh starts it in
the stack container when RECORD=true and stops it with SIGINT, after which it writes the video:

    python3 tests/sim/record.py data/sim/runs/<name>

Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

#: Both halves' size: RECORD_SIZE (such as 1920x1080) for a view laid out larger.
WIDTH_PX, HEIGHT_PX = (int(v) for v in os.environ.get('RECORD_SIZE', '1280x720').split('x'))
FPS = 15
#: ROS image encodings and ffmpeg's names for them, with bytes per pixel.
PIX_FMT = {'rgb8': ('rgb24', 3), 'bgr8': ('bgr24', 3), 'rgba8': ('rgba', 4), 'bgra8': ('bgra', 4)}


def encoder() -> list[str]:
    """Return ffmpeg's video options: the GPU's NVENC when it encodes here, else x264.

    Both near-lossless to the eye, since the videos are shared as they are. NVENC spares the
    simulator's CPU during the run, and composes an hour side by side in minutes rather than the
    better part of an hour.
    """
    probe = subprocess.run(
        [
            'ffmpeg',
            '-loglevel',
            'error',
            '-f',
            'lavfi',
            '-i',
            'color=size=256x256:rate=1',
            '-frames:v',
            '1',
            '-c:v',
            'h264_nvenc',
            '-f',
            'null',
            '-',
        ],
        capture_output=True,
        check=False,
        # ffmpeg reads stdin for its keys: from a background job it is stopped.
        stdin=subprocess.DEVNULL,
    )
    if probe.returncode == 0:
        return [
            '-c:v',
            'h264_nvenc',
            '-preset',
            'p5',
            '-tune',
            'hq',
            '-rc',
            'vbr',
            '-cq',
            '19',
            '-b:v',
            '0',
            '-pix_fmt',
            'yuv420p',
        ]
    return ['-c:v', 'libx264', '-preset', 'veryfast', '-crf', '18', '-pix_fmt', 'yuv420p']


ENCODE = encoder()


class ChaseCamera(Node):
    """Pipes each chase camera frame into ffmpeg, stamped with the wall time it arrived.

    Args:
        out: The run's folder; the video goes to follow.mp4 there.
    """

    def __init__(self, out: Path) -> None:
        super().__init__('sim_recorder')
        self.out = out
        self.ffmpeg: subprocess.Popen | None = None
        #: Wall time of the first frame, s.
        self.start_s: float | None = None
        self.create_subscription(
            Image, '/sim/follow/color/image_raw', self.on_image, qos_profile_sensor_data
        )

    def on_image(self, msg: Image) -> None:
        if msg.encoding not in PIX_FMT:
            self.get_logger().warning(
                f'Chase camera encoding {msg.encoding} not handled', throttle_duration_sec=10.0
            )
            return
        pix_fmt, depth = PIX_FMT[msg.encoding]
        if self.ffmpeg is None:
            self.ffmpeg = subprocess.Popen(
                [
                    'ffmpeg',
                    '-y',
                    '-loglevel',
                    'error',
                    '-f',
                    'rawvideo',
                    '-pix_fmt',
                    pix_fmt,
                    '-s',
                    f'{msg.width}x{msg.height}',
                    '-use_wallclock_as_timestamps',
                    '1',
                    '-i',
                    '-',
                    '-vf',
                    f'fps={FPS}',
                    *ENCODE,
                    str(self.out / 'follow.mp4'),
                ],
                stdin=subprocess.PIPE,
            )
            self.start_s = time.time()
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        self.ffmpeg.stdin.write(np.ascontiguousarray(rows[:, : msg.width * depth]).tobytes())


def encode_frames(out: Path) -> float | None:
    """Encode the chase camera's frames the simulator saved (follow_frames/, frames.txt: file,
    simulation and wall time, s): follow.mp4 on wall time, for the side-by-side video, and
    isaac.mp4 on simulation time, which runs smoothly however slowly the simulator ran. Return
    the first frame's wall time, s, or None without frames."""
    frames = out / 'follow_frames'
    index = frames / 'frames.txt'
    rows = [line.split() for line in index.read_text().splitlines()] if index.is_file() else []
    rows = [r for r in rows if len(r) == 3 and (frames / r[0]).is_file()]
    if len(rows) < 2:
        return None
    for name, column in (('follow.mp4', 2), ('isaac.mp4', 1)):
        times = [float(r[column]) for r in rows]
        steps = [b - a for a, b in zip(times, times[1:], strict=False)]
        lines = [
            f"file '{r[0]}'\nduration {max(d, 1e-3):.4f}" for r, d in zip(rows, steps, strict=False)
        ]
        # The concat demuxer takes the last file's duration only from a repeated entry.
        lines += [f"file '{rows[-1][0]}'"]
        playlist = frames / f'{name}.txt'
        playlist.write_text('\n'.join(lines) + '\n')
        subprocess.run(
            [
                'ffmpeg',
                '-y',
                '-loglevel',
                'error',
                '-f',
                'concat',
                '-safe',
                '0',
                '-i',
                str(playlist),
                '-vf',
                f'fps={FPS}',
                *ENCODE,
                str(out / name),
            ],
            check=True,
            stdin=subprocess.DEVNULL,
        )
    return float(rows[0][2])


def compose(out: Path, screen_start_s: float, follow_start_s: float) -> None:
    """Put RViz on the left and the chase camera on the right, the later of the two delayed to
    the same wall time."""
    delay_s = follow_start_s - screen_start_s
    subprocess.run(
        [
            'ffmpeg',
            '-y',
            '-loglevel',
            'error',
            '-itsoffset',
            f'{max(delay_s, 0.0):.3f}',
            '-i',
            str(out / 'follow.mp4'),
            '-itsoffset',
            f'{max(-delay_s, 0.0):.3f}',
            '-i',
            str(out / 'rviz.mp4'),
            '-filter_complex',
            f'[0:v]scale={WIDTH_PX}:{HEIGHT_PX},setsar=1[a];'
            f'[1:v]scale={WIDTH_PX}:{HEIGHT_PX},setsar=1[b];[b][a]hstack[v]',
            '-map',
            '[v]',
            *ENCODE,
            str(out / 'video.mp4'),
        ],
        check=True,
    )


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/sim/runs/latest').resolve()
    out.mkdir(parents=True, exist_ok=True)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    # Xvfb picks a free display and names it: a run stopped hard leaves its display's lock in
    # the container's /tmp, which outlives the container.
    xvfb = subprocess.Popen(
        [
            'Xvfb',
            '-displayfd',
            '1',
            '-screen',
            '0',
            f'{WIDTH_PX}x{HEIGHT_PX}x24',
            '-nolisten',
            'tcp',
        ],
        stdout=subprocess.PIPE,
        text=True,
    )
    display = f':{xvfb.stdout.readline().strip()}'
    # RViz keeps its settings in HOME, which the container may not let it write.
    home = Path('/tmp/sim_recorder_home')
    home.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, DISPLAY=display, LIBGL_ALWAYS_SOFTWARE='1', HOME=str(home))
    with open(out / 'rviz.log', 'w') as log:
        # RECORD_RVIZ: another view, such as sighthound_perception's semantic_map.rviz.
        view = os.environ.get('RECORD_RVIZ') or str(Path(__file__).with_name('record.rviz'))
        rviz = subprocess.Popen(
            ['rviz2', '-d', view, '--ros-args', '-p', 'use_sim_time:=true'],
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    # RViz draws its first frame within seconds; the capture runs from then on.
    stop.wait(10.0)
    screen = subprocess.Popen(
        [
            'ffmpeg',
            '-y',
            '-loglevel',
            'error',
            '-f',
            'x11grab',
            '-draw_mouse',
            '0',
            '-framerate',
            str(FPS),
            '-video_size',
            f'{WIDTH_PX}x{HEIGHT_PX}',
            '-i',
            f'{display}.0',
            *ENCODE,
            str(out / 'rviz.mp4'),
        ],
        stdin=subprocess.PIPE,
        env=env,
    )
    screen_start_s = time.time()
    # When RViz's capture began, wall time: other recordings of the run line up with it.
    (out / 'timing.json').write_text(json.dumps({'rviz_start_s': screen_start_s}))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    camera = ChaseCamera(out)
    while not stop.is_set():
        rclpy.spin_once(camera, timeout_sec=0.1)
    # ffmpeg finishes its file on 'q'; the chase camera's on the end of its input.
    screen.communicate(b'q', timeout=120)
    if camera.ffmpeg is not None:
        camera.ffmpeg.stdin.close()
        camera.ffmpeg.wait(timeout=120)
    rviz.terminate()
    xvfb.terminate()
    camera.destroy_node()
    rclpy.shutdown()
    # The simulator's own frames when it saved them: a subscriber can fall behind or lose the topic.
    follow_start_s = encode_frames(out) or camera.start_s
    if follow_start_s is not None:
        compose(out, screen_start_s, follow_start_s)
        print(f'Video: {out / "video.mp4"}')
    else:
        print(f'No chase camera frames (FOLLOW_CAMERA=true?): RViz alone in {out / "rviz.mp4"}')


if __name__ == '__main__':
    main()
