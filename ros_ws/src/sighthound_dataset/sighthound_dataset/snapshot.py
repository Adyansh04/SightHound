"""Snapshots on request: every camera's latest colour and depth frame written as lossless files,
with a sidecar of what a later measurement needs (intrinsics, each camera's pose, the robot's
attitude and posture), and a mark on ``/dataset/marks`` so a bag recorded beside it shows when.

    ros2 run sighthound_dataset snapshot --ros-args -p out_dir:=/sighthound/data/snapshots/s1
    ros2 service call /snapshot/take std_srvs/srv/Trigger

Python because it is dataset tooling at the operator's pace: a few frames a minute.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from sighthound_dataset.images import depth_mm, to_array, to_bgr

#: The robot's state, from the adapter: standing, walking, posture or stopped.
LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def profile_cameras() -> list[dict]:
    """Return the sensor profile's cameras (sighthound_description's ``config/sensors.yaml``)."""
    profile = (
        Path(get_package_share_directory('sighthound_description')) / 'config' / 'sensors.yaml'
    )
    return yaml.safe_load(profile.read_text())['sensors']['cameras']


def pose_of(transform) -> dict:
    """Return a TransformStamped's translation (m) and quaternion as plain lists."""
    t, q = transform.transform.translation, transform.transform.rotation
    return {'xyz_m': [t.x, t.y, t.z], 'quat_xyzw': [q.x, q.y, q.z, q.w]}


class Snapshot(Node):
    """Keeps every camera's latest frames and writes them on ``~/take``."""

    def __init__(self) -> None:
        super().__init__('snapshot')
        self.out_dir = Path(self.declare_parameter('out_dir', 'data/snapshots').value)
        self.frames = list(self.declare_parameter('frames', ['map', 'odom']).value)
        self.max_age_s = float(self.declare_parameter('max_age_s', 1.0).value)
        names = list(self.declare_parameter('cameras', ['']).value)
        cameras = [c for c in profile_cameras() if not any(names) or c['name'] in names]
        #: The newest message per camera and stream (colour, depth, info), with its arrival time.
        self.latest: dict[tuple[str, str], tuple[float, object]] = {}
        for c in cameras:
            ns = c['namespace']
            streams = {
                'colour': (Image, f'{ns}/color/image_raw'),
                'info': (CameraInfo, f'{ns}/color/camera_info'),
            }
            if c['depth']:
                streams['depth'] = (Image, f'{ns}/aligned_depth_to_color/image_raw')
            for stream, (kind, topic) in streams.items():
                self.create_subscription(
                    kind, topic, self.keeper(c['name'], stream), qos_profile_sensor_data
                )
        self.cameras = [c['name'] for c in cameras]
        self.state = {'adapter': '', 'mark': ''}
        self.sport = None
        self.create_subscription(
            String, '/adapter/state', lambda m: self.state.update(adapter=m.data), LATCHED
        )
        self.create_subscription(String, '/dataset/marks', self.on_mark, 10)
        try:
            # Imported here: Unitree's types exist only where their packages are sourced.
            from unitree_go.msg import SportModeState  # noqa: PLC0415

            self.create_subscription(
                SportModeState,
                '/sportmodestate',
                lambda m: setattr(self, 'sport', m),
                qos_profile_sensor_data,
            )
        except ImportError:
            self.get_logger().warn('No unitree_go messages: the sidecar leaves the attitude out')
        self.marks = self.create_publisher(String, '/dataset/marks', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.count = len(list(self.out_dir.glob('[0-9][0-9][0-9]'))) if self.out_dir.exists() else 0
        self.create_service(Trigger, '~/take', self.take)
        self.get_logger().info(f'Snapshots of {self.cameras} into {self.out_dir}')

    def keeper(self, camera: str, stream: str):
        """Return a callback that keeps a stream's newest message."""
        return lambda msg: self.latest.__setitem__((camera, stream), (time.monotonic(), msg))

    def on_mark(self, msg: String) -> None:
        if not msg.data.startswith('snapshot '):
            self.state['mark'] = msg.data

    def fresh(self, camera: str, stream: str):
        """Return a stream's newest message, or None when there is none within ``max_age_s``."""
        got = self.latest.get((camera, stream))
        return got[1] if got and time.monotonic() - got[0] <= self.max_age_s else None

    def take(self, _request, response):
        """Write one snapshot of every camera with a fresh frame; answer what was written."""
        self.count += 1
        folder = self.out_dir / f'{self.count:03d}'
        folder.mkdir(parents=True, exist_ok=True)
        meta = {
            'snapshot': self.count,
            'wall_time_s': time.time(),
            'stamp_s': self.get_clock().now().nanoseconds * 1e-9,
            'adapter_state': self.state['adapter'],
            'last_mark': self.state['mark'],
            'robot': self.robot(),
            'cameras': {},
        }
        for camera in self.cameras:
            entry = self.write_camera(folder, camera)
            if entry:
                meta['cameras'][camera] = entry
        (folder / 'meta.json').write_text(json.dumps(meta, indent=1))
        written = sorted(meta['cameras'])
        self.marks.publish(String(data=f'snapshot {self.count:03d} {",".join(written)}'))
        response.success = bool(written)
        response.message = (
            f'snapshot {self.count:03d}: {", ".join(written)} in {folder}'
            if written
            else f'snapshot {self.count:03d}: no fresh frame'
        )
        self.get_logger().info(response.message)
        return response

    def write_camera(self, folder: Path, camera: str) -> dict | None:
        """Write one camera's frames and return its sidecar entry, None without a fresh frame."""
        colour = self.fresh(camera, 'colour')
        if colour is None:
            return None
        entry = {
            'frame_id': colour.header.frame_id,
            'stamp_s': Time.from_msg(colour.header.stamp).nanoseconds * 1e-9,
            'colour': f'{camera}_colour.png',
            'encoding': colour.encoding,
        }
        pixels = to_array(
            colour.height,
            colour.width,
            colour.step,
            colour.encoding,
            bytes(colour.data),
            bool(colour.is_bigendian),
        )
        cv2.imwrite(str(folder / entry['colour']), to_bgr(pixels, colour.encoding))
        depth = self.fresh(camera, 'depth')
        if depth is not None:
            image = to_array(
                depth.height,
                depth.width,
                depth.step,
                depth.encoding,
                bytes(depth.data),
                bool(depth.is_bigendian),
            )
            entry['depth'] = f'{camera}_depth_mm.png'
            entry['depth_stamp_s'] = Time.from_msg(depth.header.stamp).nanoseconds * 1e-9
            cv2.imwrite(str(folder / entry['depth']), depth_mm(image, depth.encoding))
        info = self.fresh(camera, 'info')
        if info is not None:
            entry['intrinsics'] = {
                'width': info.width,
                'height': info.height,
                'k': list(info.k),
                'd': list(info.d),
                'model': info.distortion_model,
            }
        entry['pose'] = {}
        stamp = Time.from_msg(colour.header.stamp)
        for frame in self.frames:
            pose = self.pose_in(frame, colour.header.frame_id, stamp)
            if pose is not None:
                entry['pose'][frame] = pose
        return entry

    def pose_in(self, frame: str, child: str, stamp: Time) -> dict | None:
        """Return a camera's pose in ``frame`` at the image's stamp, waiting up to 0.2 s for the
        transforms; else the latest one, marked so; None when there is none."""
        try:
            tf = self.tf.lookup_transform(frame, child, stamp, timeout=Duration(seconds=0.2))
            return pose_of(tf) | {'at': 'stamp'}
        except TransformException as err:
            self.get_logger().warn(
                f'No {frame} -> {child} at the image stamp ({err}); ' 'taking the latest',
                throttle_duration_sec=10.0,
            )
        try:
            return pose_of(self.tf.lookup_transform(frame, child, Time())) | {'at': 'latest'}
        except TransformException:
            return None

    def robot(self) -> dict:
        """Return the robot's attitude, body height, speed and gait from ``/sportmodestate``."""
        s = self.sport
        if s is None:
            return {}
        roll, pitch, yaw = (float(a) for a in s.imu_state.rpy)
        return {
            'rpy_deg': [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)],
            'body_height_m': float(s.body_height),
            'velocity_mps': [float(v) for v in s.velocity],
            'mode': int(s.mode),
            'gait_type': int(s.gait_type),
        }


def main() -> None:
    rclpy.init()
    node = Snapshot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
