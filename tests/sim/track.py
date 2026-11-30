"""Records how the simulated B2 moved, for tests/sim/plot_track.py: the simulator's true pose and
body twist, where the stack put it (TF map -> base_footprint), Nav2's plans, the commands before
and after the collision monitor, the adapter's state, and the controller server's CPU use and
command rate. tests/sim/run.sh starts it beside a test (TRACK=true), in the stack container:

    python3 tests/sim/track.py data/sim/runs/<name>

Writes <run>/track.jsonl: one JSON object per line, "k" its kind and "t" simulated seconds, flushed
line by line so a killed run keeps what it had. Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as NavPath
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

#: Pose samples per simulated second, truth and map.
POSE_HZ = 10.0
#: A plan keeps a point every this far along it, m.
PLAN_STEP_M = 0.1
#: The controller server's CPU use and command rate are read this often, wall seconds.
CPU_PERIOD_S = 1.0


def yaw_of(q) -> float:
    """Return the heading of a quaternion about z, rad."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CpuMeter:
    """A process's CPU use between two readings, % of one core, found by its executable's name."""

    def __init__(self, name: str) -> None:
        self.name = name.encode()
        self.pid: int | None = None
        self.last: tuple[int, float] | None = None

    def _find(self) -> int | None:
        for d in Path('/proc').iterdir():
            if not d.name.isdigit():
                continue
            try:
                if (d / 'cmdline').read_bytes().split(b'\0')[0].endswith(self.name):
                    return int(d.name)
            except OSError:
                continue
        return None

    def percent(self) -> float | None:
        """Return the use since the last call; None on the first call or without the process."""
        self.pid = self.pid or self._find()
        if self.pid is None:
            return None
        try:
            # After "pid (comm)": state is field 3, utime and stime are fields 14 and 15.
            fields = Path(f'/proc/{self.pid}/stat').read_text().rsplit(')', 1)[1].split()
        except OSError:
            self.pid, self.last = None, None
            return None
        ticks, now = int(fields[11]) + int(fields[12]), time.monotonic()
        last, self.last = self.last, (ticks, now)
        if last is None:
            return None
        return 100.0 * (ticks - last[0]) / os.sysconf('SC_CLK_TCK') / (now - last[1])


class Track(Node):
    """Writes the samples as they come."""

    def __init__(self, path: Path) -> None:
        super().__init__('track', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.file = path.open('w', buffering=1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.truth: Odometry | None = None
        self.commands = 0
        self.cpu = CpuMeter('controller_server')
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Odometry, '/sim/ground_truth/odom', lambda m: setattr(self, 'truth', m), 10
        )
        self.create_subscription(NavPath, '/plan', self.on_plan, 10)
        for topic, kind in (('/cmd_vel_raw', 'nav2'), ('/cmd_vel', 'monitor')):
            self.create_subscription(Twist, topic, lambda m, k=kind: self.on_command(k, m), 10)
        self.create_subscription(
            String, '/adapter/state', lambda m: self.put('state', s=m.data), latched
        )
        self.create_timer(1.0 / POSE_HZ, self.on_pose)
        # Wall time: the CPU is spent in wall seconds, whatever the simulator's pace.
        self.create_timer(CPU_PERIOD_S, self.on_cpu, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def put(self, kind: str, **values) -> None:
        values = {k: round(v, 4) if isinstance(v, float) else v for k, v in values.items()}
        t = self.get_clock().now().nanoseconds / 1e9
        self.file.write(json.dumps({'t': round(t, 3), 'k': kind, **values}) + '\n')

    def on_pose(self) -> None:
        if self.truth is not None:
            p, v = self.truth.pose.pose, self.truth.twist.twist
            q = p.orientation
            roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
            self.put(
                'truth',
                x=p.position.x,
                y=p.position.y,
                yaw=yaw_of(q),
                roll=roll,
                pitch=pitch,
                vx=v.linear.x,
                vy=v.linear.y,
                wz=v.angular.z,
            )
        try:
            at = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return
        self.put(
            'map',
            x=at.transform.translation.x,
            y=at.transform.translation.y,
            yaw=yaw_of(at.transform.rotation),
        )

    def on_plan(self, msg: NavPath) -> None:
        points, last = [], None
        for pose in msg.poses:
            xy = (pose.pose.position.x, pose.pose.position.y)
            if last is None or math.dist(xy, last) >= PLAN_STEP_M:
                points.append([round(xy[0], 3), round(xy[1], 3)])
                last = xy
        if msg.poses:
            end = msg.poses[-1].pose
            points.append([round(end.position.x, 3), round(end.position.y, 3)])
            self.put('plan', xy=points, goal_yaw=yaw_of(end.orientation))

    def on_command(self, kind: str, msg: Twist) -> None:
        self.commands += kind == 'nav2'
        self.put(kind, vx=msg.linear.x, vy=msg.linear.y, wz=msg.angular.z)

    def on_cpu(self) -> None:
        pct = self.cpu.percent()
        if pct is not None:
            self.put('cpu', controller_pct=pct, command_hz=self.commands / CPU_PERIOD_S)
        self.commands = 0


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/sim/runs/latest')
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Track(out / 'track.jsonl')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.file.close()


if __name__ == '__main__':
    main()
