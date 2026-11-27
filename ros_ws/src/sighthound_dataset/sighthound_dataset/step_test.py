"""Small velocity steps through the adapter, for the gait's response on the real robot once the
adapter's first checks have passed (docs/guides/on-site-checks.md, section 3): each step of a
session file is shown and waits for Enter, then goes out on ``/cmd_vel`` at 20 Hz for its time and
stops; each is marked on ``/dataset/marks`` for the report. Ctrl-C stops sending at once, and the
adapter's watchdog stops the robot within 0.25 s. Run it beside a recording (profile gait).

    ros2 run sighthound_dataset step_test steps.yaml

A session is the simulated remote's format without presses: ``{walk: [vx, vy, wz], s: 3}`` and
``{stop: 2}``. Steps above the adapter's limits are refused before anything moves.

Python because it is a test tool at the operator's pace.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from sighthound_dataset.remote import checked_walks

#: How fast commands go out, Hz: well inside the adapter's 0.25 s watchdog.
RATE_HZ = 20.0


def send(node: Node, pub, seconds: float, walk: tuple[float, float, float]) -> None:
    """Publishes one command for ``seconds`` of wall time, then a zero command."""
    twist = Twist()
    twist.linear.x, twist.linear.y, twist.angular.z = walk
    end = time.monotonic() + seconds
    while time.monotonic() < end and rclpy.ok():
        pub.publish(twist)
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(1.0 / RATE_HZ)
    pub.publish(Twist())


def main() -> None:
    rclpy.init(args=sys.argv)
    args = rclpy.utilities.remove_ros_args(sys.argv)
    if len(args) < 2:
        sys.exit('usage: step_test <steps.yaml>')
    steps = checked_walks(yaml.safe_load(Path(args[1]).read_text()))
    node = Node('step_test')
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    marks = node.create_publisher(String, '/dataset/marks', 10)
    print(f'{len(steps)} steps. E-stop holder ready? Each waits for Enter; Ctrl-C stops.')
    try:
        for n, (seconds, walk) in enumerate(steps, 1):
            if any(walk):
                input(
                    f'[{n}/{len(steps)}] vx {walk[0]} m/s, vy {walk[1]} m/s, wz {walk[2]} rad/s '
                    f'for {seconds} s: Enter to go '
                )
            marks.publish(String(data=f'step {n} {walk[0]} {walk[1]} {walk[2]} {seconds}'))
            send(node, cmd, seconds, walk)
    except (KeyboardInterrupt, EOFError):
        print('Stopped: no more commands go out')
    finally:
        cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
