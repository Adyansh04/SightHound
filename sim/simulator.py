"""The simulated B2's physics step, its world and the run loop.

Imported by sim.py once Isaac Sim runs with its ROS 2 bridge (rclpy from the sourced Jazzy). Each
physics step (``app.physics_hz``) reads the B2's joints and trunk, answers the sport API requests
that came in, asks the sport mode for motor commands, applies Unitree's motor law
(tau = tau_ff + kp (q* - q) + kd (dq* - dq), clipped to the motors' limits) as joint torques, and
publishes /lowstate, /sportmodestate, /lf/sportmodestate and /clock. Ground truth goes to /sim/...
Sim-only, so Python.
"""

from __future__ import annotations

import os
import threading
import time
import traceback
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import carb
import isaacsim.core.experimental.utils.app as app_utils
import legs
import numpy as np
import omni.usd
import rclpy
import robot
import sensors
import sport_mode as sm
import unitree_io
import world
import yaml
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
from nav_msgs.msg import Odometry
from omni.kit.loop import _loop
from policy import WalkPolicy
from pxr import Sdf, UsdPhysics
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

QOS_CLOCK = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
QOS_TRUTH = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
GRAVITY = np.array([0.0, 0.0, -9.81])
ROBOT_PRIM = '/World/B2'
#: Height added at spawn, so the straight-legged USD pose clears the ground, m.
SPAWN_CLEARANCE_M = 0.25
#: A teleported B2 is let go this high above the ground (m), so no foot starts inside it.
TELEPORT_DROP_M = 0.05
#: Largest difference in ground height under the feet (m) a teleported B2 is put down on.
TELEPORT_UNEVEN_M = 0.08
GROUND_PRIM = '/World/Ground'
#: Kit's index of the ACES tone mapping operator (/rtx/post/tonemap/op).
TONEMAP_ACES = 6


def quat_matrix(quat_wxyz: np.ndarray) -> np.ndarray:
    """Return the rotation matrix of a quaternion (w, x, y, z)."""
    w, x, y, z = quat_wxyz
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def find_articulation_root(stage, under: str) -> str:
    """Return the prim path of the first articulation root below a prim.

    Raises:
        RuntimeError: If there is none.
    """
    for prim in stage.Traverse():
        if str(prim.GetPath()).startswith(under) and prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    raise RuntimeError(f'No articulation root below {under}')


def find_body(stage, under: str, name: str) -> str:
    """Return the prim path of the rigid body called name below a prim.

    Raises:
        RuntimeError: If there is none.
    """
    for prim in stage.Traverse():
        if (
            str(prim.GetPath()).startswith(under)
            and prim.GetName() == name
            and prim.HasAPI(UsdPhysics.RigidBodyAPI)
        ):
            return str(prim.GetPath())
    raise RuntimeError(f'No rigid body {name} below {under}')


class StepStats:
    """Wall time the physics callback takes, averaged between two status lines."""

    def __init__(self) -> None:
        self.total_s, self.steps = 0.0, 0

    def add(self, duration_s: float) -> None:
        """Count one step that took duration_s."""
        self.total_s += duration_s
        self.steps += 1

    def take_mean_ms(self) -> float:
        """Return the mean step time in milliseconds since the last call, and start over."""
        mean_ms = 1000.0 * self.total_s / max(self.steps, 1)
        self.total_s, self.steps = 0.0, 0
        return mean_ms


class B2:
    """The B2: its articulation, Unitree's motor law, its sport mode and its DDS interface.

    Args:
        node: The simulator's node.
        cfg: The whole sim.yaml.
        root: Prim path of the articulation root.
    """

    def __init__(self, node, cfg: dict, root: str) -> None:
        self.log = node.get_logger()
        self.cfg = cfg
        self.root = root
        self.physics_dt_s = 1.0 / float(cfg['app']['physics_hz'])
        self.limits = np.asarray(cfg['robot']['torque_limits'], dtype=float)
        pcfg = cfg['policy']
        self.default_q = np.asarray(pcfg['default_q'], dtype=float)
        self.sport = sm.SportMode(
            cfg['sport_mode'], WalkPolicy(pcfg), self.default_q, pcfg['decimation']
        )
        self.io = unitree_io.UnitreeIO(node)
        #: The trunk's latest position and quaternion (w, x, y, z) in the world, from the physics
        #: step.
        self.trunk_pose: tuple[np.ndarray, np.ndarray] | None = None
        #: A sim-only placement asked for on /sim/teleport (x, y, yaw), applied in the physics step.
        self.teleport = None
        from geometry_msgs.msg import Pose2D

        node.create_subscription(
            Pose2D, '/sim/teleport', lambda m: setattr(self, 'teleport', (m.x, m.y, m.theta)), 10
        )
        self.pub_odom = node.create_publisher(Odometry, '/sim/ground_truth/odom', QOS_CLOCK)
        self.view = None
        self.sim_view = None
        self.last_error = ''
        self.prev_lin = np.zeros(3)
        self.prev_feet = legs.feet_in_base(self.default_q)
        self.tau = np.zeros(12)
        self.state_period_s = 1.0 / float(cfg['sport_mode']['state_hz'])
        self.lf_period_s = 1.0 / float(cfg['sport_mode']['lf_state_hz'])
        self.next_state_s = self.next_lf_s = self.next_odom_s = 0.0
        drift = cfg['sport_mode']['odometry_drift']
        self.drift_scale, self.drift_yaw = float(drift['scale']), float(drift['yaw_per_rad'])
        self.odom_position = np.zeros(3)
        self.odom_yaw_error = 0.0
        self.prev_true = None
        #: The published IMU's error: white noise per sample and a constant gyro bias per run.
        self.imu = cfg['sensors']['imu']
        self.rng = np.random.default_rng(cfg['world'].get('seed') or 0)
        self.gyro_bias = self.rng.normal(0.0, float(self.imu['gyro_bias_rad_s']), 3)

    def ensure(self) -> None:
        """Build the physics views when there are none or they went stale; start standing."""
        if self.view is not None and self.sim_view.is_valid:
            return
        import omni.physics.tensors as tensors

        self.sim_view = tensors.create_simulation_view(
            'numpy', stage_id=omni.usd.get_context().get_stage_id(), backend='physx'
        )
        self.sim_view.set_subspace_roots('/')
        view = self.sim_view.create_articulation_view(self.root)
        names = list(view.shared_metatype.dof_names)
        missing = [n for n in legs.JOINT_NAMES if n not in names]
        if missing:
            raise RuntimeError(f'The articulation lacks the joints {missing}: it has {names}')
        self.index = np.array([names.index(n) for n in legs.JOINT_NAMES])
        self.num_dofs = len(names)
        self.indices = np.array([0], dtype=np.int32)
        self.view = view
        #: The implicit drives' (stiffness, damping) as last set; None after a view rebuild.
        self.gains = None
        self.put_standing(view.get_root_transforms()[0][:2])
        self.log.info(f'B2 articulation ready: {self.num_dofs} joints, mapped to Unitree order')

    def put_standing(self, xy, yaw: float | None = None, ground_m: float = 0.0) -> None:
        """Set the robot upright at the default pose, at rest, at a position (and yaw, rad), its
        feet just above the ground height ground_m (m)."""
        r = self.cfg['robot']
        yaw = float(r['start_yaw']) if yaw is None else yaw
        pose = np.array(
            [
                [
                    xy[0],
                    xy[1],
                    ground_m + float(r['start_height']),
                    0.0,
                    0.0,
                    np.sin(yaw / 2.0),
                    np.cos(yaw / 2.0),
                ]
            ],
            dtype=np.float32,
        )
        q = np.zeros((1, self.num_dofs), dtype=np.float32)
        q[0, self.index] = self.default_q
        self.view.set_root_transforms(pose, self.indices)
        self.view.set_root_velocities(np.zeros((1, 6), dtype=np.float32), self.indices)
        self.view.set_dof_positions(q, self.indices)
        self.view.set_dof_velocities(np.zeros((1, self.num_dofs), dtype=np.float32), self.indices)

    def _free_ground(self, x: float, y: float, yaw: float) -> float | None:
        """Return the ground height (m) under a B2 standing at (x, y, yaw), or None when a foot
        would stand on anything but the ground, the ground under the feet differs by more than
        TELEPORT_UNEVEN_M (the B2 is put down level and would tip over) or anything stands in the
        robot's box."""
        from omni.physx import get_physx_scene_query_interface

        query = get_physx_scene_query_interface()
        robot_prefix = '/'.join(self.root.split('/')[:3])
        c, s = np.cos(yaw), np.sin(yaw)
        heights = []
        for fx, fy, _ in legs.feet_in_base(self.default_q):
            hits = []
            # From below the lowest ceiling down to well under the lowest ground; the B2 itself
            # does not count.
            query.raycast_all(
                carb.Float3(x + c * fx - s * fy, y + s * fx + c * fy, 2.5),
                carb.Float3(0.0, 0.0, -1.0),
                5.0,
                lambda h: hits.append((h.distance, h.collision, h.position[2])) or True,
            )
            hits = sorted(h for h in hits if not h[1].startswith(robot_prefix))
            if not hits or hits[0][1] != GROUND_PRIM:
                return None
            heights.append(hits[0][2])
        ground_m = max(heights)
        if ground_m - min(heights) > TELEPORT_UNEVEN_M:
            return None
        blocking = []

        def report(hit) -> bool:
            if hit.collision != GROUND_PRIM and not hit.collision.startswith(robot_prefix):
                blocking.append(hit.collision)
            return True

        # The trunk and legs, 0.1 to 0.7 m above the ground, with 10 cm to spare around them.
        query.overlap_box(
            carb.Float3(0.65, 0.35, 0.3),
            carb.Float3(x, y, ground_m + 0.4),
            carb.Float4(0.0, 0.0, np.sin(yaw / 2.0), np.cos(yaw / 2.0)),
            report,
            False,
        )
        return None if blocking else float(ground_m)

    def step(self, t_s: float) -> None:
        """Run one physics step's control; a failure drops the views for a rebuild."""
        if self.view is None:
            return
        try:
            self._step(t_s)
            self.last_error = ''
        except Exception as error:  # noqa: BLE001 - the physics callback must survive a stale view
            if str(error) != self.last_error:
                self.last_error = str(error)
                self.log.warning(f'B2 step failed, rebuilding the views: {traceback.format_exc()}')
            self.view = None

    def _step(self, t_s: float) -> None:
        view = self.view
        q = view.get_dof_positions()[0][self.index].astype(float)
        dq = view.get_dof_velocities()[0][self.index].astype(float)
        pose = view.get_root_transforms()[0].astype(float)
        velocity = view.get_root_velocities()[0].astype(float)
        position = pose[:3]
        quat = np.array([pose[6], pose[3], pose[4], pose[5]])
        rotation = quat_matrix(quat)
        lin, ang = velocity[:3], velocity[3:]
        self.trunk_pose = (position.copy(), quat.copy())
        gyro = rotation.T @ ang
        accel = rotation.T @ ((lin - self.prev_lin) / self.physics_dt_s - GRAVITY)
        self.prev_lin = lin

        for service, request in self.io.take_requests():
            if service == 'sport':
                code = self.sport.request(request.header.identity.api_id, request.parameter)
                self.io.respond('sport', request, code)
            else:
                self.io.answer_motion_switcher(request)
        if self.teleport is not None:
            x, y, yaw = self.teleport
            self.teleport = None
            ground_m = self._free_ground(x, y, yaw)
            if ground_m is None:
                self.log.warning(f'Teleport to ({x:.2f}, {y:.2f}) refused: something is in the way')
            else:
                self.put_standing((x, y), yaw, ground_m + TELEPORT_DROP_M)
                self.sport.recovered()
                return
        if self.sport.reset_requested:
            self.log.info('Recovery: putting the B2 back on its feet (a reset in simulation)')
            self.put_standing(position[:2])
            self.sport.recovered()
            return

        command = self.sport.step(sm.State(t_s=t_s, q=q, dq=dq, quat_wxyz=quat, gyro_body=gyro))
        tau = command.tau_ff + command.kp * (command.q - q) + command.kd * (command.dq - dq)
        self.tau = np.clip(tau, -self.limits, self.limits)
        forces = np.zeros((1, self.num_dofs), dtype=np.float32)
        if command.implicit:
            # The motors' own PD, far faster than the physics rate: PhysX's implicit drives.
            self._set_gains(command.kp, command.kd)
            view.set_dof_position_targets(self._sim_order(command.q), self.indices)
            view.set_dof_velocity_targets(self._sim_order(command.dq), self.indices)
            forces[0, self.index] = command.tau_ff
        else:
            # The walking policy's PD as it trained: torques computed at the physics rate.
            self._set_gains(np.zeros(12), np.zeros(12))
            forces[0, self.index] = self.tau
        view.set_dof_actuation_forces(forces, self.indices)

        # The sport mode works on the true rates (as the policy was calibrated); the published
        # IMU reads like the robot's.
        gyro = gyro + self.gyro_bias + self.rng.normal(0.0, float(self.imu['gyro_noise_rad_s']), 3)
        accel = accel + self.rng.normal(0.0, float(self.imu['accel_noise_m_s2']), 3)
        self.io.publish_low(
            dt_s=self.physics_dt_s,
            q=q,
            dq=dq,
            tau=self.tau,
            quat_wxyz=quat,
            gyro_body=gyro,
            accel_body=accel,
        )
        self._odometry(position, lin, quat)
        feet = legs.feet_in_base(q)
        feet_speed = (feet - self.prev_feet) / self.physics_dt_s
        self.prev_feet = feet
        if (
            t_s >= self.next_state_s - 0.5 * self.physics_dt_s
            or t_s >= self.next_lf_s - 0.5 * self.physics_dt_s
        ):
            body_height = float(-(feet @ rotation.T)[:, 2].mean() + legs.FOOT_RADIUS_M)
            fields = dict(
                t_s=t_s,
                error_code=self.sport.error_code,
                mode=self.sport.mode,
                walking=self.sport.phase == sm.Phase.WALKING,
                quat_wxyz=quat,
                gyro_body=gyro,
                accel_body=accel,
                position=self.odom_position,
                velocity=lin * (1.0 + self.drift_scale),
                body_height=body_height,
                feet_body=feet,
                feet_speed_body=feet_speed,
            )
            # Half a physics step of slack: float time must not skip a due message.
            if t_s >= self.next_state_s - 0.5 * self.physics_dt_s:
                self.io.publish_sport(low_frequency=False, **fields)
                self.next_state_s = max(self.next_state_s + self.state_period_s, t_s)
            if t_s >= self.next_lf_s - 0.5 * self.physics_dt_s:
                self.io.publish_sport(low_frequency=True, **fields)
                self.next_lf_s = max(self.next_lf_s + self.lf_period_s, t_s)
        if t_s >= self.next_odom_s:
            self._publish_truth(t_s, position, quat, lin, ang)
            self.next_odom_s = t_s + 0.02

    def _sim_order(self, values: np.ndarray) -> np.ndarray:
        """Return 12 values in Unitree's joint order as the articulation's (1, dofs) array."""
        out = np.zeros((1, self.num_dofs), dtype=np.float32)
        out[0, self.index] = values
        return out

    def _set_gains(self, kp: np.ndarray, kd: np.ndarray) -> None:
        """Set the implicit drives' stiffness and damping, only when they change."""
        if (
            self.gains is not None
            and np.array_equal(self.gains[0], kp)
            and np.array_equal(self.gains[1], kd)
        ):
            return
        self.view.set_dof_stiffnesses(self._sim_order(kp), self.indices)
        self.view.set_dof_dampings(self._sim_order(kd), self.indices)
        self.gains = (np.array(kp, dtype=float), np.array(kd, dtype=float))

    def _odometry(self, position: np.ndarray, lin: np.ndarray, quat: np.ndarray) -> None:
        """Integrate odometry like leg odometry: ground truth with a scale and yaw drift."""
        yaw = float(
            np.arctan2(
                2 * (quat[0] * quat[3] + quat[1] * quat[2]), 1 - 2 * (quat[2] ** 2 + quat[3] ** 2)
            )
        )
        if self.prev_true is not None:
            step = position - self.prev_true[0]
            d_yaw = np.arctan2(np.sin(yaw - self.prev_true[1]), np.cos(yaw - self.prev_true[1]))
            self.odom_yaw_error += self.drift_yaw * abs(d_yaw)
            c, s = np.cos(self.odom_yaw_error), np.sin(self.odom_yaw_error)
            step = np.array([c * step[0] - s * step[1], s * step[0] + c * step[1], step[2]])
            self.odom_position = self.odom_position + step * (1.0 + self.drift_scale)
        else:
            self.odom_position = position.copy()
        self.prev_true = (position.copy(), yaw)

    def _publish_truth(self, t_s, position, quat, lin, ang) -> None:
        msg = Odometry()
        msg.header.stamp = Time(seconds=t_s).to_msg()
        msg.header.frame_id = 'world'
        msg.child_frame_id = 'base_link'
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y, p.z = (float(v) for v in position)
        o.w, o.x, o.y, o.z = (float(v) for v in quat)
        # nav_msgs carries the twist in the child frame (base_link), not the header's.
        rotation = quat_matrix(np.asarray(quat, dtype=float))
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        v.x, v.y, v.z = (float(x) for x in rotation.T @ np.asarray(lin, dtype=float))
        w.x, w.y, w.z = (float(x) for x in rotation.T @ np.asarray(ang, dtype=float))
        self.pub_odom.publish(msg)


class FollowCamera:
    """A chase camera for videos (sim.yaml app.follow_camera), not one of the B2's sensors.

    It stands behind and above the trunk, looking ahead of it, and is pulled in front of any wall
    or ceiling between it and the trunk (PhysX raycasts); the trunk's position and heading are
    low-passed first, so the gait's rocking stays out of the picture.

    Args:
        stage: The stage.
        cfg: sim.yaml's ``app.follow_camera``.
        render_hz: Frames rendered a second.
        frames: Where its frames are also saved on simulation time (sensors.FrameSaver), if
            anywhere.
    """

    PATH = '/World/Follow/camera'

    def __init__(self, stage, cfg: dict, render_hz: float, frames: Path | None = None) -> None:
        from omni.physx import get_physx_scene_query_interface

        self.stage, self.cfg = stage, cfg
        self.query = get_physx_scene_query_interface()
        product = sensors.add_camera(
            stage,
            self.PATH,
            np.eye(4),
            {
                'name': 'follow',
                'namespace': '/sim/follow',
                'depth': False,
                'width_px': cfg['width_px'],
                'height_px': cfg['height_px'],
                'fx_px': cfg['fx_px'],
                'near_m': 0.05,
                'far_m': 200.0,
                'rate_hz': cfg['rate_hz'],
            },
            render_hz,
        )
        #: Saves the frames to disk when a folder is given.
        self.frames = (
            sensors.FrameSaver(product, frames, float(cfg['rate_hz']))
            if frames is not None
            else None
        )
        #: The low-passed trunk: simulation time (s), position (m) and heading (rad).
        self.state: tuple[float, np.ndarray, float] | None = None

    def close(self) -> None:
        """Write the saved frames still queued."""
        if self.frames is not None:
            self.frames.close()

    def update(self, t_s: float, position: np.ndarray, quat_wxyz: np.ndarray) -> None:
        """Save the frame just rendered when one is due, then place the camera for the trunk's
        pose at simulation time t_s (seconds)."""
        if self.frames is not None:
            self.frames.tick(t_s)
        w, x, y, z = quat_wxyz
        yaw = float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        if self.state is None:
            self.state = (t_s, position.copy(), yaw)
        else:
            t0, p0, yaw0 = self.state
            k = 1.0 - float(np.exp(-max(t_s - t0, 0.0) / float(self.cfg['smoothing_s'])))
            turn = float(np.arctan2(np.sin(yaw - yaw0), np.cos(yaw - yaw0)))
            self.state = (t_s, p0 + k * (position - p0), yaw0 + k * turn)
        _, p, yaw = self.state
        heading = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        target = p + float(self.cfg['look_ahead_m']) * heading
        # The arm starts above the trunk, so its ray leaves the robot's own colliders behind.
        pivot = p + np.array([0.0, 0.0, 0.4])
        eye = (
            p
            - float(self.cfg['behind_m']) * heading
            + np.array([0.0, 0.0, float(self.cfg['above_m'])])
        )
        arm = eye - pivot
        reach = float(np.linalg.norm(arm))
        hits = []
        self.query.raycast_all(
            carb.Float3(*pivot),
            carb.Float3(*(arm / reach)),
            reach,
            lambda hit: hits.append(hit) or True,
        )
        walls = [hit.distance for hit in hits if not hit.collision.startswith(ROBOT_PRIM)]
        if walls:
            eye = pivot + arm / reach * max(min(walls) - 0.3, 0.5)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = showcase_rotation(eye, target), eye
        sensors.move_camera(self.stage, self.PATH, T)


def trunk_matrix(b2: B2) -> np.ndarray | None:
    """Return the trunk's pose in the world (4 x 4, m), or None before the first physics step."""
    if b2.trunk_pose is None:
        return None
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = quat_matrix(b2.trunk_pose[1]), b2.trunk_pose[0]
    return T


def simulate(
    app,
    cfg: dict,
    b2: B2,
    stats: StepStats,
    log,
    stop: threading.Event,
    per_frame: list,
    follow: FollowCamera | None = None,
) -> None:
    """Run frames until the app closes, stop is set or run_s passes; tick the per-frame sinks
    (depth publishers, mask recorders); move the follow camera; log."""
    period_s = cfg['app']['status_period_s']
    wall0, sim0, updates = time.perf_counter(), SimulationManager.get_simulation_time(), 0
    deadline = cfg['app'].get('run_s')
    started = time.perf_counter()
    ensure_error = ''
    while app.is_running() and not stop.is_set():
        try:
            b2.ensure()
            ensure_error = ''
        except Exception as error:  # noqa: BLE001 - the views cannot be built while physics stops
            if repr(error) != ensure_error:
                ensure_error = repr(error)
                log.warning(f'B2 articulation view not ready, retrying: {ensure_error}')
        app.update()
        updates += 1
        sim_s = SimulationManager.get_simulation_time()
        for sink in per_frame:
            sink.tick(sim_s)
        if follow is not None and b2.trunk_pose is not None:
            follow.update(sim_s, *b2.trunk_pose)
        now = time.perf_counter()
        if now - wall0 > period_s:
            sim_now = SimulationManager.get_simulation_time()
            log.info(
                f'Simulation time {sim_now:.1f} s, real-time factor '
                f'{(sim_now - sim0) / (now - wall0):.2f}, {updates / (now - wall0):.1f} '
                f'frames/s, physics callback {stats.take_mean_ms():.3f} ms, sport mode '
                f'{b2.sport.phase.value}'
            )
            wall0, sim0, updates = now, sim_now, 0
        if deadline is not None and now - started > deadline:
            log.info(f'Ran for {deadline} s: stopping')
            break


def run(app, cfg: dict, stop: threading.Event) -> None:
    """Build the world and the B2, then simulate until the app closes or stop is set.

    Args:
        app: The running SimulationApp, with the ROS 2 bridge enabled.
        cfg: The whole sim.yaml.
        stop: Set by a signal to end the run.
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('b2_sim')
    log = node.get_logger()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, name='rclpy', daemon=True)
    writer = None
    follow = None
    try:
        stage = omni.usd.get_context().get_stage()
        here = Path(__file__).resolve().parent
        world_cfg = yaml.safe_load(
            (here / 'config/worlds' / f'{cfg["world"]["name"]}.yaml').read_text()
        )
        truth = world.build(
            stage, world_cfg, Path(cfg['world']['assets_dir']), cfg['world'].get('seed')
        )
        for problem in world.check_placement(stage, world_cfg):
            log.warning(problem)
        # Exposed like a camera: ACES tone mapping at the world's film ISO.
        settings = carb.settings.get_settings()
        settings.set('/rtx/post/tonemap/op', TONEMAP_ACES)
        settings.set('/rtx/post/tonemap/filmIso', float(world_cfg['light'].get('film_iso', 200.0)))
        pub_truth = node.create_publisher(String, '/sim/ladders', QOS_TRUTH)
        pub_truth.publish(String(data=world.truth_json(truth)))
        r = cfg['robot']
        usd, urdf = robot.import_robot(Path(r['urdf']), Path(r['usd_cache']), r['packages'])
        prim = stage.DefinePrim(Sdf.Path(ROBOT_PRIM), 'Xform')
        prim.GetReferences().AddReference(usd)
        variants = prim.GetVariantSets()
        if 'Physics' in variants.GetNames():
            variants.GetVariantSet('Physics').SetVariantSelection('physx')
        start = r['start_xy']
        # The USD's legs hang straight (feet 0.73 m below the trunk) until the first physics
        # frames put the B2 in its stand pose: spawned clear of the ground.
        world._xform(
            prim,
            [start[0], start[1], float(r['start_height']) + SPAWN_CLEARANCE_M],
            (0.0, 0.0, float(np.degrees(r['start_yaw']))),
        )
        app.update()
        root = find_articulation_root(stage, ROBOT_PRIM)
        b2 = B2(node, cfg, root)
        render_hz = float(cfg['app']['render_hz'])
        lidar = cfg['sensors']['lidar']
        if lidar['enabled']:
            body, T = robot.frame_in_body(urdf, lidar['frame'])
            T = T @ np.block(
                [
                    [np.eye(3), np.reshape(lidar.get('mount_offset_m', [0, 0, 0]), (3, 1))],
                    [np.zeros((1, 3)), np.ones((1, 1))],
                ]
            )
            sensors.add_lidar(
                stage,
                f'{find_body(stage, ROBOT_PRIM, body)}/lidar',
                T,
                lidar,
                Path(cfg['world']['assets_dir']),
            )
        masks_cfg = cfg['app']['ground_truth_masks']
        masks = Path(os.environ['GT_MASKS']) if os.getenv('GT_MASKS') else None
        if masks is not None:
            masks.mkdir(parents=True, exist_ok=True)
            (masks / 'ladders.json').write_text(world.truth_json(truth))
            writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='masks')
        per_frame = []
        for k, camera in enumerate(cfg['sensors']['cameras']):
            body, T = robot.frame_in_body(urdf, camera['frame'])
            if 'optical' in camera:
                # The colour optical frame its driver hangs on the URDF frame.
                T = T @ robot.pose_matrix(
                    camera['optical']['xyz_m'], np.radians(camera['optical']['rpy_deg'])
                )
            render_product = sensors.add_camera(
                stage,
                f'{find_body(stage, ROBOT_PRIM, body)}/{camera["name"]}',
                T,
                camera,
                render_hz,
            )
            if camera['depth']:
                noise = {**cfg['sensors']['depth_noise'], **camera.get('depth_noise', {})}
                per_frame.append(
                    sensors.DepthPublisher(
                        node, render_product, camera, noise, (cfg['world'].get('seed') or 0) + k
                    )
                )
            if masks is not None and camera['name'] in masks_cfg['cameras']:
                # The B2's cameras sit on its trunk, so T is the optical frame in the trunk.
                per_frame.append(
                    sensors.MaskRecorder(
                        render_product,
                        camera['name'],
                        T,
                        lambda: trunk_matrix(b2),
                        [ladder['id'] for ladder in truth],
                        ROBOT_PRIM,
                        masks,
                        masks_cfg,
                        writer,
                    )
                )
        # Colour cameras: sensor grain and motion blur (RTX post-processing, every camera).
        colour = cfg['sensors']['colour']
        settings.set('/rtx/post/tvNoise/enabled', float(colour['grain_amount']) > 0)
        settings.set('/rtx/post/tvNoise/enableFilmGrain', True)
        settings.set('/rtx/post/tvNoise/grainAmount', float(colour['grain_amount']))
        for effect in (
            'Scanlines',
            'ScrollBug',
            'Vignetting',
            'VignettingFlickering',
            'WaveDistortion',
            'VerticalLines',
            'GhostFlickering',
            'RandomSplotches',
        ):
            settings.set(f'/rtx/post/tvNoise/enable{effect}', False)
        settings.set('/rtx/post/motionblur/enabled', bool(colour['motion_blur']))
        for shot in world_cfg.get('showcase', []) if cfg['app']['showcase'] else []:
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = showcase_rotation(shot['eye'], shot['target']), shot['eye']
            sensors.add_camera(
                stage,
                f'/World/Showcase/{shot["name"]}',
                T,
                {
                    'name': shot['name'],
                    'namespace': f'/sim/showcase/{shot["name"]}',
                    'depth': False,
                    'width_px': 1920,
                    'height_px': 1080,
                    'fx_px': 1400.0,
                    'near_m': 0.05,
                    'far_m': 200.0,
                    'rate_hz': 1.0,
                },
                render_hz,
            )
        follow_cfg = cfg['app']['follow_camera']
        frames = Path(os.environ['FOLLOW_FRAMES']) if os.getenv('FOLLOW_FRAMES') else None
        follow = (
            FollowCamera(stage, follow_cfg, render_hz, frames) if follow_cfg['enabled'] else None
        )
        pub_clock = node.create_publisher(Clock, '/clock', QOS_CLOCK)
        stats = StepStats()

        def on_physics_step(_dt_s: float, _context) -> None:
            started = time.perf_counter()
            t_s = SimulationManager.get_simulation_time()
            pub_clock.publish(Clock(clock=Time(seconds=t_s).to_msg()))
            b2.step(t_s)
            stats.add(time.perf_counter() - started)

        physics_hz = cfg['app']['physics_hz']
        SimulationManager.setup_simulation(dt=1.0 / physics_hz, device='cpu')
        loop_runner = _loop.acquire_loop_interface()
        loop_runner.set_manual_step_size(1.0 / render_hz)
        loop_runner.set_manual_mode(True)
        settings.set(
            '/app/runLoops/main/rateLimitFrequency',
            render_hz * float(cfg['app']['real_time_factor']),
        )
        settings.set('/app/runLoops/main/rateLimitEnabled', bool(cfg['app']['real_time']))
        settings.set('/persistent/simulation/minFrameRate', 1)
        SimulationManager.register_callback(
            on_physics_step, event=SimulationEvent.PHYSICS_POST_STEP
        )
        spin_thread.start()
        app_utils.play()
        for _ in range(3):
            app.update()
        log.info(
            f'Running world {world_cfg["name"]}: physics {physics_hz} Hz, render '
            f'{render_hz} Hz, articulation {root}, {len(truth)} ladders'
        )
        if os.getenv('GUI_SHOTS'):
            # The B2 stands (its views built) before the first shot.
            b2.ensure()
            gui_shots(app, world_cfg, truth, Path(os.getenv('GUI_SHOTS')), log)
            # Shots only: Kit's renderer can hang in its shutdown after a window capture.
            log.info('Window shots done: exiting')
            os._exit(0)
        simulate(app, cfg, b2, stats, log, stop, per_frame, follow)
        log.info('Shutting down')
    finally:
        if writer is not None:
            writer.shutdown(wait=True)
        if follow is not None:
            follow.close()
        app_utils.stop()
        executor.shutdown(timeout_sec=5.0)
        if spin_thread.is_alive():
            spin_thread.join(timeout=5.0)
        node.destroy_node()
        rclpy.shutdown()


def gui_shots(app, world_cfg: dict, truth: list[dict], out: Path, log) -> None:
    """Save the Isaac Sim window looking at each defective ladder, selected in the stage tree, and
    from each review viewpoint (the app runs with its UI: LIVESTREAM=true)."""
    import math

    app_utils.enable_extension('omni.kit.renderer.capture')
    import omni.kit.renderer_capture
    from omni.kit.viewport.utility import get_active_viewport
    from omni.kit.viewport.utility.camera_state import ViewportCameraState
    from omni.physx import get_physx_scene_query_interface
    from pxr import Gf

    query = get_physx_scene_query_interface()

    def clear(eye: np.ndarray, target: np.ndarray, own: str) -> bool:
        ray = eye - target
        hits = []
        query.raycast_all(
            carb.Float3(*target),
            carb.Float3(*(ray / np.linalg.norm(ray))),
            float(np.linalg.norm(ray)),
            lambda h: hits.append(h.collision) or True,
        )
        return all(h.startswith(own) for h in hits)

    views = []
    for ladder in truth:
        if ladder['expected'] == 'PASS':
            continue
        x, y, z = ladder['xyz']
        standing = ladder['face_deg'] is not None
        target = np.array([x, y, z + (0.9 if standing else 0.1)])
        # Three quarters from the climbing side at eye height (from above for a lying ladder),
        # turning further round until nothing stands between the eye and the ladder.
        for offset in (30.0, -30.0, 0.0, 60.0, -60.0, 90.0, -90.0):
            bearing = math.radians((ladder['face_deg'] if standing else ladder['yaw_deg']) + offset)
            eye = np.array([x + 3.0 * math.cos(bearing), y + 3.0 * math.sin(bearing), z + 1.7])
            if clear(eye, target, f'/World/Ladders/{ladder["id"]}'):
                break
        views.append((ladder['id'], eye.tolist(), target.tolist(), ladder['id']))
        if ladder.get('label_xyz') is None:
            continue
        # The label close up, from in front of its face; none when something hides it.
        target = np.asarray(ladder['label_xyz'], dtype=float)
        for offset in (0.0, 25.0, -25.0, 50.0, -50.0):
            bearing = math.radians(ladder['label_facing_deg'] + offset)
            eye = target + np.array([0.7 * math.cos(bearing), 0.7 * math.sin(bearing), 0.1])
            if clear(eye, target, f'/World/Ladders/{ladder["id"]}'):
                views.append((f'{ladder["id"]}_label', eye.tolist(), target.tolist(), ladder['id']))
                break
    for shot in world_cfg.get('showcase', []):
        nearest = min(
            truth, default=None, key=lambda lad: math.dist(lad['xyz'][:2], shot['target'][:2])
        )
        views.append((shot['name'], shot['eye'], shot['target'], nearest and nearest['id']))
    out.mkdir(parents=True, exist_ok=True)
    viewport = get_active_viewport()
    capture = omni.kit.renderer_capture.acquire_renderer_capture_interface()
    for name, eye, target, selected in views:
        omni.usd.get_context().get_selection().set_selected_prim_paths(
            [f'/World/Ladders/{selected}'] if selected else [], True
        )
        camera = ViewportCameraState(viewport.camera_path, viewport)
        camera.set_position_world(Gf.Vec3d(*eye), True)
        camera.set_target_world(Gf.Vec3d(*target), True)
        for _ in range(90):
            app.update()
        path = out / f'{world_cfg["name"]}_{name}.png'
        capture.capture_next_frame_swapchain(str(path))
        for _ in range(10):
            app.update()
        capture.wait_async_capture()
        log.info(f'GUI shot {path}')


def showcase_rotation(eye, target) -> np.ndarray:
    """Return an optical frame (z forward, x right, y down) at eye looking at target, z up."""
    forward = np.asarray(target, dtype=float) - np.asarray(eye, dtype=float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    return np.column_stack([right, down, forward])
