"""A report of one recorded bag, for tuning the stack and the simulator from the real robot: each
topic's rate, gaps and stamp lag; the lidar's points, its floor noise and returns off the robot's
own body; each camera's sharpness and brightness and each depth camera's fill and noise standing
still; the IMU's noise and bias standing still; the gait's response to each held command (speed
reached, lag, stop); the postures reached; and the marks.

    ros2 run sighthound_dataset bag_report <session>/bag [--out <dir>]

Writes report.md and report.json beside the bag unless --out names a folder. Python because it is
offline dataset tooling over a few minutes of data.
"""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from sighthound_dataset.analysis import (
    CLOUD_EVERY,
    IMAGE_EVERY,
    STILL_MPS,
    STILL_RPS,
    Series,
    body_returns,
    floor_noise_m,
    rate_stats,
    response,
    sharpness,
    steps_of,
)
from sighthound_dataset.images import to_array


def stamp_s(msg) -> float | None:
    """Return a message's header stamp in seconds, None when it has none or it is zero."""
    header = getattr(msg, 'header', None)
    if header is None:
        return None
    t = header.stamp.sec + header.stamp.nanosec * 1e-9
    return t if t > 0 else None


def cloud_points(msg) -> np.ndarray:
    """Return a PointCloud2's x, y, z as an N x 3 float array, NaN rows dropped."""
    fields = {f.name: f.offset for f in msg.fields}
    if not {'x', 'y', 'z'} <= fields.keys():
        return np.empty((0, 3), np.float32)
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, msg.point_step)
    xyz = np.stack(
        [raw[:, fields[k] : fields[k] + 4].copy().view('<f4')[:, 0] for k in ('x', 'y', 'z')],
        axis=1,
    )
    return xyz[np.isfinite(xyz).all(axis=1)]


class Report:
    """Reads a bag once and gathers every section's numbers."""

    def __init__(self, bag: Path, body_box: tuple | None) -> None:
        self.bag = bag
        self.body_box = body_box
        self.series: dict[str, Series] = defaultdict(Series)
        self.types: dict[str, str] = {}
        self.marks: list[tuple[float, str]] = []
        self.cmd: list[tuple[float, list[float]]] = []
        #: The remote's sticks as commands, in stick units: forward, left, turn left.
        self.sticks: list[tuple[float, list[float]]] = []
        self.sport: list[tuple[float, list[float], list[float], float]] = []
        self.imu: list[tuple[float, list[float], list[float]]] = []
        self.lidar: dict[str, list] = defaultdict(list)
        self.images: dict[str, list[tuple[float, float, float]]] = defaultdict(list)
        self.depth: dict[str, list[tuple[float, np.ndarray]]] = defaultdict(list)
        self.tf: set[tuple[str, str]] = set()
        self.counts: dict[str, int] = defaultdict(int)

    def read(self) -> None:
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=str(self.bag)), rosbag2_py.ConverterOptions('cdr', 'cdr')
        )
        self.types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        kinds = {name: get_message(kind) for name, kind in self.types.items()}
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            t = t_ns * 1e-9
            s = self.series[topic]
            s.received.append(t)
            s.sizes.append(len(data))
            self.counts[topic] += 1
            kind = self.types[topic]
            if not self.wanted(topic, kind):
                continue
            msg = deserialize_message(data, kinds[topic])
            stamped = stamp_s(msg)
            if stamped is not None:
                s.lags.append(t - stamped)
            self.take(topic, kind, t, msg)

    def wanted(self, topic: str, kind: str) -> bool:
        """Whether a message is decoded: the kinds a section reads, every n-th large one and every
        n-th transform; the rest (/lowstate at 500 Hz) only count toward the rates."""
        if kind in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/PointCloud2'):
            every = IMAGE_EVERY if kind.endswith('Image') else CLOUD_EVERY
            return self.counts[topic] % every == 1 or 'depth' in topic
        if kind == 'tf2_msgs/msg/TFMessage':
            return topic == '/tf_static' or self.counts[topic] % 50 == 1
        return topic in ('/dataset/marks', '/cmd_vel', '/sportmodestate') or kind in (
            'unitree_go/msg/WirelessController',
        )

    def take(self, topic: str, kind: str, t: float, msg) -> None:
        if topic == '/dataset/marks':
            self.marks.append((t, msg.data))
        elif topic == '/cmd_vel':
            self.cmd.append((t, [msg.linear.x, msg.linear.y, msg.angular.z]))
        elif kind == 'unitree_go/msg/WirelessController':
            # Unitree's sticks: ly forward, lx to the right, rx turns right.
            self.sticks.append((t, [round(msg.ly, 2), round(-msg.lx, 2), round(-msg.rx, 2)]))
        elif kind == 'unitree_go/msg/SportModeState':
            if topic == '/sportmodestate':
                self.sport.append(
                    (t, list(msg.velocity), list(msg.imu_state.rpy), float(msg.body_height))
                )
                self.imu.append(
                    (t, list(msg.imu_state.gyroscope), list(msg.imu_state.accelerometer))
                )
        elif kind == 'sensor_msgs/msg/PointCloud2':
            xyz = cloud_points(msg)
            self.lidar[topic].append(
                (
                    len(xyz),
                    floor_noise_m(xyz),
                    body_returns(xyz, self.body_box),
                    float(np.median(np.linalg.norm(xyz, axis=1))) if len(xyz) else 0.0,
                )
            )
        elif kind == 'sensor_msgs/msg/Image':
            self.take_image(topic, t, msg)
        elif kind == 'tf2_msgs/msg/TFMessage':
            for tr in msg.transforms:
                self.tf.add((tr.header.frame_id, tr.child_frame_id))

    def take_image(self, topic: str, t: float, msg) -> None:
        try:
            pixels = to_array(
                msg.height,
                msg.width,
                msg.step,
                msg.encoding,
                bytes(msg.data),
                bool(msg.is_bigendian),
            )
        except ValueError:
            return
        if 'depth' in topic:
            if self.counts[topic] % 2 == 0:
                return
            mm = pixels.astype(np.float32)
            if msg.encoding == '32FC1':
                mm = np.nan_to_num(mm, nan=0.0, posinf=0.0) * 1000.0
            self.depth[topic].append((t, mm))
            return
        gray = pixels if pixels.ndim == 2 else cv2.cvtColor(pixels[..., :3], cv2.COLOR_RGB2GRAY)
        small = cv2.resize(gray, (gray.shape[1] // 2, gray.shape[0] // 2))
        self.images[topic].append((t, sharpness(small), float(np.mean(small))))

    def standing(self) -> np.ndarray:
        """Return the times the robot stood still, from /sportmodestate."""
        if not self.sport:
            return np.empty(0)
        t = np.array([s[0] for s in self.sport])
        v = np.array([s[1] for s in self.sport])
        gyro = np.array([i[1] for i in self.imu]) if self.imu else np.zeros((len(t), 3))
        still = (np.linalg.norm(v[:, :2], axis=1) < STILL_MPS) & (np.abs(gyro[:, 2]) < STILL_RPS)
        return t[still]

    def depth_noise(self, frames: list[tuple[float, np.ndarray]]) -> dict:
        """Return a depth camera's fill and its temporal noise standing still, centre window."""
        if not frames:
            return {}
        fill = [float(np.count_nonzero(f) / f.size) for _, f in frames]
        out = {'frames': len(frames), 'valid_share': float(np.median(fill))}
        still = self.standing()
        if len(still):
            near = [f for t, f in frames if np.min(np.abs(still - t)) < 0.05]
            if len(near) >= 5:
                stack = np.stack(near[:30])
                h, w = stack.shape[1:]
                win = stack[:, h // 3 : 2 * h // 3, w // 3 : 2 * w // 3]
                ok = (win > 0).all(axis=0)
                if np.count_nonzero(ok) > 100:
                    std = np.std(win[:, ok], axis=0)
                    out |= {
                        'still_noise_mm_median': float(np.median(std)),
                        'at_depth_mm_median': float(np.median(win[0][ok])),
                    }
        return out

    def imu_noise(self) -> dict:
        still = set(np.round(self.standing(), 3))
        rows = [(g, a) for t, g, a in self.imu if round(t, 3) in still]
        if len(rows) < 50:
            return {}
        g = np.array([r[0] for r in rows])
        a = np.array([r[1] for r in rows])
        return {
            'samples': len(rows),
            'gyro_std_rps': np.std(g, axis=0).tolist(),
            'gyro_bias_rps': np.mean(g, axis=0).tolist(),
            'accel_std_mps2': np.std(a, axis=0).tolist(),
            'gravity_mps2': float(np.mean(np.linalg.norm(a, axis=1))),
        }

    def gait(self) -> list[dict]:
        """Return each held command's response: from /cmd_vel (m/s, rad/s), or with none, from
        the remote's sticks (stick units, where the gain is the speed of a full stick)."""
        commands = self.cmd or self.sticks
        if not commands or not self.sport:
            return []
        source = 'cmd_vel' if self.cmd else 'sticks'
        tc = np.array([c[0] for c in commands])
        cc = np.array([c[1] for c in commands])
        ts = np.array([s[0] for s in self.sport])
        # Body speeds: the planar velocity turned into the body by the yaw, and the gyro's z.
        yaw = np.array([s[2][2] for s in self.sport])
        world = np.array([s[1][:2] for s in self.sport])
        vx = np.cos(yaw) * world[:, 0] + np.sin(yaw) * world[:, 1]
        vy = -np.sin(yaw) * world[:, 0] + np.cos(yaw) * world[:, 1]
        wz = np.array([i[1][2] for i in self.imu]) if self.imu else np.zeros(len(ts))
        body = np.c_[vx, vy, wz[: len(ts)]]
        out = []
        for step in steps_of(tc, cc):
            cmd = step[2]
            if not any(abs(c) > 1e-6 for c in cmd):
                continue
            axis = int(np.argmax(np.abs(cmd)))
            out.append(
                {
                    'start_s': step[0] - tc[0],
                    'held_s': step[1] - step[0],
                    'command': cmd,
                    'source': source,
                    'axis': 'vx vy wz'.split()[axis],
                }
                | response(step, ts, body, axis)
                | {'stop': self.stop(step[1], ts, body)}
            )
        return out

    def stop(self, end: float, t: np.ndarray, body: np.ndarray) -> dict:
        """Return how long and how far the robot moved on after a held command ended: zero
        commands or none at all after it, the same to the robot's watchdog."""
        start = end
        after = t >= start
        speed = np.linalg.norm(body[after, :2], axis=1)
        if len(speed) < 2:
            return {}
        still = np.nonzero(speed < STILL_MPS)[0]
        n = still[0] if len(still) else len(speed) - 1
        tt = t[after][: n + 1]
        dist = float(np.sum(speed[:n] * np.diff(tt))) if n > 0 else 0.0
        return {'time_s': float(tt[-1] - start), 'distance_m': dist}

    def postures(self) -> list[dict]:
        """Return each posture mark's attitude reached and how long it took to settle."""
        if not self.sport:
            return []
        t = np.array([s[0] for s in self.sport])
        rpy = np.degrees(np.array([s[2] for s in self.sport]))
        height = np.array([s[3] for s in self.sport])
        out = []
        for when, text in self.marks:
            if not text.startswith('posture '):
                continue
            window = (t >= when) & (t <= when + 8.0)
            if np.count_nonzero(window) < 10:
                continue
            r, h, tt = rpy[window], height[window], t[window]
            final = r[-1]
            off = np.nonzero(np.max(np.abs(r - final), axis=1) > 1.7)[0]
            settle = float(tt[off[-1] + 1] - when) if len(off) and off[-1] + 1 < len(tt) else 0.0
            out.append(
                {
                    'preset': text.split()[1],
                    'roll_pitch_yaw_deg': final.tolist(),
                    'yaw_change_deg': float(final[2] - r[0][2]),
                    'body_height_m': float(h[-1]),
                    'settle_s': settle,
                }
            )
        return out

    def summary(self) -> dict:
        lidar = {}
        for topic, rows in self.lidar.items():
            noise = [r[1] for r in rows if r[1] is not None]
            lidar[topic] = {
                'scans_analysed': len(rows),
                'points_median': float(np.median([r[0] for r in rows])),
                'range_median_m': float(np.median([r[3] for r in rows])),
                'floor_noise_mm': 1000 * float(np.median(noise)) if noise else None,
                'body_returns_max': int(max(r[2] for r in rows)),
            }
        cameras = {
            t: {
                'frames_analysed': len(v),
                'sharpness_median': float(np.median([x[1] for x in v])),
                'sharpness_p10': float(np.percentile([x[1] for x in v], 10)),
                'brightness_median': float(np.median([x[2] for x in v])),
            }
            for t, v in self.images.items()
            if v
        }
        return {
            'bag': str(self.bag),
            'topics': {
                t: {'type': self.types.get(t, '')} | rate_stats(s)
                for t, s in sorted(self.series.items())
            },
            'tf_pairs': sorted(f'{a} -> {b}' for a, b in self.tf),
            'lidar': lidar,
            'cameras': cameras,
            'depth': {t: self.depth_noise(v) for t, v in self.depth.items()},
            'imu_still': self.imu_noise(),
            'gait': self.gait(),
            'postures': self.postures(),
            'marks': [
                {'t_s': t - self.series['/dataset/marks'].received[0], 'text': m}
                for t, m in self.marks
            ]
            if self.marks
            else [],
        }


def markdown(r: dict) -> str:
    """Return the report's numbers as tables, one section each."""

    def fmt(v) -> str:
        if isinstance(v, float):
            return f'{v:.3g}'
        if isinstance(v, list):
            return ', '.join(fmt(x) for x in v)
        return '' if v is None else str(v)

    lines = [
        f'# Bag report: {r["bag"]}',
        '',
        '## Topics',
        '',
        '| Topic | Count | Rate (Hz) | Max gap (s) | Stamp lag median (s) | Bytes |',
        '|---|---|---|---|---|---|',
    ]
    for t, s in r['topics'].items():
        lines.append(
            f'| `{t}` | {s["count"]} | {fmt(s.get("rate_hz"))} | {fmt(s.get("max_gap_s"))}'
            f' | {fmt(s.get("stamp_lag_median_s"))} | {fmt(s["mean_bytes"])} |'
        )
    sections = [('Lidar', r['lidar']), ('Cameras', r['cameras']), ('Depth', r['depth'])]
    for title, rows in sections:
        if not rows:
            continue
        keys = sorted({k for v in rows.values() for k in v})
        lines += [
            '',
            f'## {title}',
            '',
            '| Topic | ' + ' | '.join(keys) + ' |',
            '|---' * (len(keys) + 1) + '|',
        ]
        lines += [
            f'| `{t}` | ' + ' | '.join(fmt(v.get(k)) for k in keys) + ' |' for t, v in rows.items()
        ]
    if r['imu_still']:
        lines += ['', '## IMU standing still', '']
        lines += [f'- {k}: {fmt(v)}' for k, v in r['imu_still'].items()]
    if r['gait']:
        lines += [
            '',
            '## Gait: each held command',
            '',
            '| Start (s) | Held (s) | Command vx vy wz | Axis | Reached | Gain | Lag (s) | Stop |',
            '|---|---|---|---|---|---|---|---|',
        ]
        for g in r['gait']:
            stop = g.get('stop') or {}
            stop_text = (
                f'{fmt(stop.get("time_s"))} s, {fmt(stop.get("distance_m"))} m' if stop else ''
            )
            lines.append(
                f'| {fmt(g["start_s"])} | {fmt(g["held_s"])} | {fmt(g["command"])} | '
                f'{g.get("axis", "")} | {fmt(g.get("reached"))} | {fmt(g.get("gain"))} | '
                f'{fmt(g.get("lag_s"))} | {stop_text} |'
            )
    if r['postures']:
        lines += [
            '',
            '## Postures',
            '',
            '| Preset | Roll, pitch, yaw (deg) | Yaw change (deg) | '
            'Body height (m) | Settle (s) |',
            '|---|---|---|---|---|',
        ]
        lines += [
            f'| {p["preset"]} | {fmt(p["roll_pitch_yaw_deg"])} | {fmt(p["yaw_change_deg"])} | '
            f'{fmt(p["body_height_m"])} | {fmt(p["settle_s"])} |'
            for p in r['postures']
        ]
    if r['marks']:
        lines += ['', '## Marks', ''] + [f'- {fmt(m["t_s"])} s: {m["text"]}' for m in r['marks']]
    if r['tf_pairs']:
        lines += ['', '## TF', ''] + [f'- `{p}`' for p in r['tf_pairs']]
    return '\n'.join(lines) + '\n'


def body_box() -> tuple | None:
    """Return the lidar front end's body box (lidar frame), when its config is installed."""
    try:
        from ament_index_python.packages import get_package_share_directory  # noqa: PLC0415

        path = (
            Path(get_package_share_directory('sighthound_localization'))
            / 'config'
            / 'lidar_front_end.yaml'
        )
        params = next(iter(yaml.safe_load(path.read_text()).values()))['ros__parameters']
        return params['body_box_min_m'], params['body_box_max_m']
    except (LookupError, OSError, KeyError, StopIteration, TypeError):
        return None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('bag', type=Path, help='the bag folder (with metadata.yaml)')
    parser.add_argument('--out', type=Path, help='where report.md and report.json go')
    args = parser.parse_args()
    if not (args.bag / 'metadata.yaml').exists():
        parser.error(f'{args.bag} holds no metadata.yaml: is it a closed bag folder?')
    report = Report(args.bag, body_box())
    report.read()
    result = report.summary()
    out = args.out or args.bag.parent
    out.mkdir(parents=True, exist_ok=True)
    (out / 'report.json').write_text(json.dumps(result, indent=1, default=float))
    (out / 'report.md').write_text(markdown(result))
    print(
        f'Report in {out / "report.md"}: {len(result["topics"])} topics, '
        f'{len(result["gait"])} gait steps, {len(result["postures"])} postures, '
        f'{len(result["marks"])} marks'
    )
