"""The simulated B2's Unitree DDS interface, as the real robot serves it.

ROS 2 topic ``/x`` is DDS topic ``rt/x`` with Unitree's own types (unitree_go, unitree_api), so
unitree_ros2 nodes and unitree_sdk2 clients talk to the simulator as to the robot:

- in: ``/api/sport/request`` and ``/api/motion_switcher/request`` (unitree_api/Request);
- out: ``/api/sport/response``, ``/api/motion_switcher/response`` (unitree_api/Response),
  ``/lowstate`` (unitree_go/LowState), ``/sportmodestate`` and ``/lf/sportmodestate``
  (unitree_go/SportModeState).

Requests arrive on the rclpy thread and wait in a queue for the physics step, which answers them.
Sim-only, so Python.
"""

from __future__ import annotations

import collections
import json
import threading

import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from unitree_api.msg import Request, Response
from unitree_go.msg import LowState, SportModeState

#: Requests and answers: none may be lost.
QOS_API = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
#: State: only the newest counts; reliable also serves best-effort subscribers.
QOS_STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
#: Motion switcher API IDs (unitree_sdk2 b2/motion_switcher): CheckMode answers the sport mode.
CHECK_MODE = 1001
#: The B2's 12 motors sit at indices 0 to 11 of LowState.motor_state[20].
NUM_MOTORS = 12
#: Unitree's motor mode for an enabled FOC motor.
MOTOR_MODE_FOC = 0x01


def rpy_from_quat(quat_wxyz: np.ndarray) -> np.ndarray:
    """Return roll, pitch, yaw (rad) of a rotation quaternion (w, x, y, z)."""
    w, x, y, z = quat_wxyz
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.array([roll, pitch, yaw])


class UnitreeIO:
    """Publishers and subscriptions of the B2's DDS interface.

    Args:
        node: The simulator's node.
    """

    def __init__(self, node: Node) -> None:
        self.node = node
        #: Guards ``requests``, filled on the rclpy thread and drained by the physics step.
        self.lock = threading.Lock()
        self.requests: collections.deque[tuple[str, Request]] = collections.deque(maxlen=200)
        node.create_subscription(
            Request, '/api/sport/request', lambda m: self._queue('sport', m), QOS_API
        )
        node.create_subscription(
            Request,
            '/api/motion_switcher/request',
            lambda m: self._queue('motion_switcher', m),
            QOS_API,
        )
        self.responses = {
            'sport': node.create_publisher(Response, '/api/sport/response', QOS_API),
            'motion_switcher': node.create_publisher(
                Response, '/api/motion_switcher/response', QOS_API
            ),
        }
        self.pub_low = node.create_publisher(LowState, '/lowstate', QOS_STATE)
        self.pub_sport = node.create_publisher(SportModeState, '/sportmodestate', QOS_STATE)
        self.pub_sport_lf = node.create_publisher(SportModeState, '/lf/sportmodestate', QOS_STATE)
        self.low = LowState()
        self.low.head = [0xFE, 0xEF]
        self.low.level_flag = 0xFF
        self.low.bms_state.soc = 100
        self.low.power_v = 58.0
        self.sport = SportModeState()
        self.tick_ms = 0

    def _queue(self, service: str, msg: Request) -> None:
        with self.lock:
            self.requests.append((service, msg))

    def take_requests(self) -> list[tuple[str, Request]]:
        """Return and forget the requests that came since the last call (physics step)."""
        with self.lock:
            taken = list(self.requests)
            self.requests.clear()
        return taken

    def respond(self, service: str, request: Request, code: int, data: str = '') -> None:
        """Answer a request with a status code, unless it asked for no reply."""
        if request.header.policy.noreply:
            return
        msg = Response()
        msg.header.identity.id = request.header.identity.id
        msg.header.identity.api_id = request.header.identity.api_id
        msg.header.status.code = int(code)
        msg.data = data
        self.responses[service].publish(msg)

    def answer_motion_switcher(self, request: Request) -> None:
        """Answer the motion switcher: the sport mode ("normal") is the active service."""
        data = ''
        if request.header.identity.api_id == CHECK_MODE:
            data = json.dumps({'form': '0', 'name': 'normal'})
        self.respond('motion_switcher', request, 0, data)

    def _imu(self, imu, quat_wxyz, gyro_body, accel_body) -> None:
        imu.quaternion = [float(v) for v in quat_wxyz]
        imu.gyroscope = [float(v) for v in gyro_body]
        imu.accelerometer = [float(v) for v in accel_body]
        imu.rpy = [float(v) for v in rpy_from_quat(quat_wxyz)]
        imu.temperature = 40

    def publish_low(
        self,
        *,
        dt_s: float,
        q: np.ndarray,
        dq: np.ndarray,
        tau: np.ndarray,
        quat_wxyz: np.ndarray,
        gyro_body: np.ndarray,
        accel_body: np.ndarray,
    ) -> None:
        """Publish /lowstate: motors 0 to 11, the trunk IMU, a full battery."""
        self.tick_ms += int(round(dt_s * 1000.0))
        msg = self.low
        msg.tick = self.tick_ms & 0xFFFFFFFF
        self._imu(msg.imu_state, quat_wxyz, gyro_body, accel_body)
        for i in range(NUM_MOTORS):
            motor = msg.motor_state[i]
            motor.mode = MOTOR_MODE_FOC
            motor.q = motor.q_raw = float(q[i])
            motor.dq = motor.dq_raw = float(dq[i])
            motor.tau_est = float(tau[i])
            motor.temperature = 40
        self.pub_low.publish(msg)

    def publish_sport(
        self,
        *,
        t_s: float,
        low_frequency: bool,
        error_code: int,
        mode: int,
        walking: bool,
        quat_wxyz: np.ndarray,
        gyro_body: np.ndarray,
        accel_body: np.ndarray,
        position: np.ndarray,
        velocity: np.ndarray,
        body_height: float,
        feet_body: np.ndarray,
        feet_speed_body: np.ndarray,
    ) -> None:
        """Publish /sportmodestate (or /lf/sportmodestate): mode, odometry, feet."""
        msg = self.sport
        msg.stamp.sec = int(t_s)
        msg.stamp.nanosec = int((t_s - int(t_s)) * 1e9)
        msg.error_code = int(error_code)
        self._imu(msg.imu_state, quat_wxyz, gyro_body, accel_body)
        msg.mode = int(mode)
        msg.progress = 0.0
        # Gait 1 is Unitree's trot; 0 idle.
        msg.gait_type = 1 if walking else 0
        msg.foot_raise_height = 0.08 if walking else 0.0
        msg.position = [float(v) for v in position]
        msg.body_height = float(body_height)
        msg.velocity = [float(v) for v in velocity]
        msg.yaw_speed = float(gyro_body[2])
        msg.foot_position_body = [float(v) for v in feet_body.flatten()]
        msg.foot_speed_body = [float(v) for v in feet_speed_body.flatten()]
        (self.pub_sport_lf if low_frequency else self.pub_sport).publish(msg)
