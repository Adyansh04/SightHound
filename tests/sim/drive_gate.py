"""Phase 0 test: how far Nav2's drive_on_heading walks the B2 against what
it is asked, forward and backward, measured on the simulator's ground truth. Run by
tests/sim/run.sh <world> <s> drive_gate with the navigation stack up:

    python3 tests/sim/drive_gate.py data/sim/runs/<name>

Writes drive_gate.json: per try the asked distance and speed, the walked distance along the start
heading, the sideways drift, the heading change and the time taken.
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point
from nav2_msgs.action import DriveOnHeading
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

TRIES = [(d, s) for s in (0.10, 0.15) for d in (0.2, 0.4, 0.6, -0.2, -0.4, -0.6)] * 2


class Gate(Node):
    def __init__(self) -> None:
        super().__init__('drive_gate')
        self.pose = None
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_odom, 10)
        self.client = ActionClient(self, DriveOnHeading, '/drive_on_heading')

    def on_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def spin_for(self, s: float) -> None:
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main() -> None:
    out = Path(sys.argv[1])
    rclpy.init()
    gate = Gate()
    while gate.pose is None or not gate.client.wait_for_server(timeout_sec=1.0):
        gate.spin_for(1.0)
    # The server exists before its lifecycle activates and rejects goals until then.
    gate.spin_for(20.0)
    results = []
    for distance, speed in TRIES:
        start = gate.pose
        goal = DriveOnHeading.Goal()
        goal.target = Point(x=distance)
        goal.speed = math.copysign(speed, distance)
        goal.time_allowance.sec = 30
        t0 = time.time()
        for _ in range(10):
            future = gate.client.send_goal_async(goal)
            while not future.done():
                gate.spin_for(0.05)
            handle = future.result()
            if handle.accepted:
                break
            gate.spin_for(3.0)
        status = 'rejected'
        if handle.accepted:
            result = handle.get_result_async()
            while not result.done():
                gate.spin_for(0.05)
            status = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(result.result().status,
                                                                     str(result.result().status))
        took = time.time() - t0
        gate.spin_for(2.0)  # the gait's stop lag
        end = gate.pose
        dx, dy = end[0] - start[0], end[1] - start[1]
        along = dx * math.cos(start[2]) + dy * math.sin(start[2])
        side = -dx * math.sin(start[2]) + dy * math.cos(start[2])
        turn = math.degrees(math.atan2(math.sin(end[2] - start[2]), math.cos(end[2] - start[2])))
        row = {'asked_m': distance, 'speed_mps': speed, 'status': status,
               'walked_m': round(along, 3), 'error_m': round(along - distance, 3),
               'drift_m': round(side, 3), 'turn_deg': round(turn, 1), 'took_s': round(took, 1)}
        results.append(row)
        print(json.dumps(row), flush=True)
    (out / 'drive_gate.json').write_text(json.dumps(results, indent=1))
    gate.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
