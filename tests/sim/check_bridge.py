"""Checks that Isaac Sim's ROS 2 bridge loads Unitree's messages and publishes them over Cyclone DDS.

Run with Isaac Sim's Python in the sim image:

    /isaac-sim/python.sh tests/sim/check_bridge.py
"""

from isaacsim import SimulationApp

app = SimulationApp({'headless': True})
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

app_utils.enable_extension('isaacsim.ros2.bridge')
app.update()
import os  # noqa: E402

import rclpy  # noqa: E402
from unitree_api.msg import Request  # noqa: E402
from unitree_go.msg import LowState, SportModeState  # noqa: E402

rclpy.init()
node = rclpy.create_node('bridge_check')
pub = node.create_publisher(LowState, '/lowstate', 1)
msg = LowState()
msg.motor_state[0].q = 0.5
pub.publish(msg)
print(
    'BRIDGE OK',
    os.environ.get('RMW_IMPLEMENTATION'),
    os.environ.get('ROS_DISTRO'),
    type(SportModeState()).__name__,
    type(Request()).__name__,
    len(msg.motor_state),
)
node.destroy_node()
rclpy.shutdown()
app.close()
