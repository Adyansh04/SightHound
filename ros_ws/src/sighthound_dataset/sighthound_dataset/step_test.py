"""Small velocity steps through the adapter, for the gait's response on the real robot once the
adapter's first checks have passed (docs/guides/on-site-checks.md, section 3): each step of a
session file is shown and waits for Enter, then goes out on ``/cmd_vel`` at 20 Hz for its time and
stops; each is marked on ``/dataset/marks`` for the report. Ctrl-C stops sending at once, and the
adapter's watchdog stops the robot within 0.25 s. An e-stop (the remote's R1+R2, or
``/adapter/stop``) ends the session: nothing more goes out, so a resume cannot restart it. Run it
beside a recording (profile gait).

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
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from sighthound_dataset.remote import checked_walks

#: How fast commands go out, Hz: well inside the adapter's 0.25 s watchdog.
RATE_HZ = 20.0


def send(
    node: Node, pub, seconds: float, walk: tuple[float, float, float], states: list[str]
) -> bool:
    """Publishes one command for ``seconds`` of wall time, then a zero command.

    Returns:
        False if the adapter's state (``states``, newest last) turned ``stopped`` meanwhile.
    """
    twist = Twist()
    twist.linear.x, twist.linear.y, twist.angular.z = walk
    end = time.monotonic() + seconds
    while time.monotonic() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.0)
        if states[-1:] == ['stopped']:
            break
        pub.publish(twist)
        time.sleep(1.0 / RATE_HZ)
    pub.publish(Twist())
    return states[-1:] != ['stopped']


def main() -> None:
    rclpy.init(args=sys.argv)
    args = rclpy.utilities.remove_ros_args(sys.argv)
    if len(args) < 2:
        sys.exit('usage: step_test <steps.yaml>')
    steps = checked_walks(yaml.safe_load(Path(args[1]).read_text()))
    node = Node('step_test')
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    marks = node.create_publisher(String, '/dataset/marks', 10)
    states: list[str] = []
    node.create_subscription(
        String,
        '/adapter/state',
        lambda msg: states.append(msg.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    # The adapter's state is latched: it arrives once the two have discovered each other.
    end = time.monotonic() + 3.0
    while not states and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not states:
        sys.exit('No /adapter/state: start the adapter first')
    if states[-1] == 'stopped':
        sys.exit('The adapter is stopped: resume it (R2+A on the remote, or /adapter/resume) first')
    print(f'{len(steps)} steps. E-stop holder ready (R1+R2)? Each waits for Enter; Ctrl-C stops.')
    try:
        for n, (seconds, walk) in enumerate(steps, 1):
            if any(walk):
                input(
                    f'[{n}/{len(steps)}] vx {walk[0]} m/s, vy {walk[1]} m/s, wz {walk[2]} rad/s '
                    f'for {seconds} s: Enter to go '
                )
            marks.publish(String(data=f'step {n} {walk[0]} {walk[1]} {walk[2]} {seconds}'))
            if not send(node, cmd, seconds, walk, states):
                print(f'E-stop at step {n}: the session ends, nothing more goes out')
                break
    except (KeyboardInterrupt, EOFError):
        print('Stopped: no more commands go out')
    finally:
        cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
