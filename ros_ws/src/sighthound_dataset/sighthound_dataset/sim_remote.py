"""Unitree's remote in simulation: plays a session of walks, stops and button presses, publishing
the remote's state on ``/wirelesscontroller`` as the robot does and, standing in for Unitree's
firmware that walks the real robot on the sticks, the same walk on ``/cmd_vel`` through the adapter.
Refuses to run without simulated time: on the robot, the real remote and firmware do this.

    ros2 run sighthound_dataset sim_remote session.yaml --ros-args -p use_sim_time:=true

A session is a YAML list of steps, each one of:
    {walk: [vx, vy, wz], s: 3.0}    hold the sticks so the robot walks (m/s, m/s, rad/s) for s
    {stop: 2.0}                     sticks released for that long
    {press: "R1+A"}                 press a combination for 0.3 s, then release it
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time

from sighthound_dataset.remote import timeline

#: How fast the remote's state goes out, Hz.
RATE_HZ = 20.0
#: The firmware's full stick: the speeds a stick at 1 asks for (m/s, m/s, rad/s). The real
#: mapping is the robot's own; the report measures it from the bag.
FULL_STICK = (1.0, 0.6, 1.0)


class SimRemote(Node):
    """Publishes the remote and the walk on the simulator's clock."""

    def __init__(self) -> None:
        super().__init__('sim_remote')
        from unitree_go.msg import WirelessController  # noqa: PLC0415 (Unitree's types)

        self.message = WirelessController
        self.remote = self.create_publisher(WirelessController, '/wirelesscontroller', 10)
        self.walk = self.create_publisher(Twist, '/cmd_vel', 10)

    def simulated(self) -> bool:
        return bool(self.get_parameter('use_sim_time').value)

    def hold(self, seconds: float, walk: tuple[float, float, float], keys: int) -> None:
        """Publishes one segment for ``seconds`` of simulated time."""
        end = self.get_clock().now().nanoseconds * 1e-9 + seconds
        msg = self.message()
        # Unitree's sticks: ly forward, lx to the right, rx turns right.
        msg.ly = float(walk[0] / FULL_STICK[0])
        msg.lx = float(-walk[1] / FULL_STICK[1])
        msg.rx = float(-walk[2] / FULL_STICK[2])
        msg.keys = keys
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = walk
        while rclpy.ok() and self.get_clock().now().nanoseconds * 1e-9 < end:
            self.remote.publish(msg)
            if any(walk):
                self.walk.publish(twist)
            rclpy.spin_once(self, timeout_sec=1.0 / RATE_HZ)
            time.sleep(1.0 / RATE_HZ)


def main() -> None:
    rclpy.init(args=sys.argv)
    args = rclpy.utilities.remove_ros_args(sys.argv)
    if len(args) < 2:
        sys.exit('usage: sim_remote <session.yaml> --ros-args -p use_sim_time:=true')
    node = SimRemote()
    if not node.simulated():
        node.get_logger().error('Refused: use_sim_time is false; on the robot the remote walks it')
        sys.exit(1)
    while rclpy.ok() and node.get_clock().now() == Time(clock_type=node.get_clock().clock_type):
        rclpy.spin_once(node, timeout_sec=0.1)
    segments = timeline(yaml.safe_load(Path(args[1]).read_text()))
    node.get_logger().info(
        f'Playing {len(segments)} segments, '
        f'{sum(s[0] for s in segments):.0f} s of simulated time'
    )
    try:
        for seconds, walk, keys in segments:
            node.hold(seconds, walk, keys)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
