"""The B2's sport mode as the simulator plays it: Unitree's high-level API over a walking policy and
a standing posture controller.

On the robot Unitree's own sport service does this; here the physics step drives this class with
the measured state each step and applies the joint commands it returns. API IDs, parameters,
limits and the mode numbers follow Unitree's B2 developer documentation and its ROS 2 B2 client.
Sim-only, so Python; pure NumPy, so the tests drive it without Isaac Sim. Joint order FR, FL, RR,
RL (hip, thigh, calf).
"""

from __future__ import annotations

import json
import logging
from dataclasses import dataclass, field
from enum import Enum

import legs
import numpy as np
from policy import quat_rotate_inverse

log = logging.getLogger('sim.sport_mode')

# Unitree B2 sport API IDs (unitree_sdk2 include/unitree/robot/b2/sport/sport_api.hpp).
DAMP, BALANCE_STAND, STOP_MOVE, STAND_UP, STAND_DOWN, RECOVERY_STAND = range(1001, 1007)
MOVE, SWITCH_GAIT, BODY_HEIGHT, SPEED_LEVEL = 1008, 1011, 1013, 1015
TRAJECTORY_FOLLOW, CONTINUOUS_GAIT, MOVE_TO_POS, SWITCH_MOVE_MODE = 1018, 1019, 1036, 1038
HAND_STAND, AUTO_RECOVERY_SET, FREE_WALK, CLASSIC_WALK, FAST_WALK = 1039, 1040, 1045, 1049, 1050
# Euler(roll, pitch, yaw) goes out as 1051 with {"x", "y", "z"} (Unitree's ROS 2 B2 client);
# the Python SDK sends the same ID as FreeEuler {"data": bool}.
EULER, FREE_HEIGHT, GAIT_HEIGHT, VISION_WALK = 1051, 1052, 1053, 1101
#: Accepted and remembered, no effect on the simulated gait.
STORED_SWITCHES = (
    SWITCH_GAIT,
    CONTINUOUS_GAIT,
    FREE_WALK,
    CLASSIC_WALK,
    FAST_WALK,
    FREE_HEIGHT,
    GAIT_HEIGHT,
)
NOT_SUPPORTED = (TRAJECTORY_FOLLOW, MOVE_TO_POS, HAND_STAND, VISION_WALK)

# Response codes: 0 success; -1 "the current state does not allow the call" (Unitree's B2-W doc);
# 3203 an API the service does not implement.
OK, STATE_REFUSED, NOT_IMPLEMENTED = 0, -1, 3203
#: unitree_sdk2's client keep-alive (ROBOT_API_ID_INTERNAL_API_NOOP), answered OK.
INTERNAL_NOOP = 2
# SportModeState.mode (Unitree's B2 doc).
MODE_IDLE, MODE_BALANCE, MODE_LOCOMOTION, MODE_LIE_DOWN = 0, 1, 3, 5
MODE_JOINT_LOCK, MODE_DAMPING, MODE_RECOVERY, MODE_EULER = 6, 7, 8, 20
#: SportModeState.error_code the simulator sets while the robot lies fallen (its own choice).
ERROR_FALLEN = 1


class Phase(Enum):
    """What the simulated sport mode is doing."""

    DAMP = 'damp'
    LYING = 'lying'
    STANDING = 'standing'
    BALANCE = 'balance'
    WALKING = 'walking'
    FALLEN = 'fallen'


@dataclass
class State:
    """The robot as the physics step measures it."""

    t_s: float
    q: np.ndarray
    dq: np.ndarray
    quat_wxyz: np.ndarray
    gyro_body: np.ndarray


@dataclass
class Command:
    """Unitree motor commands for the 12 joints: tau = tau_ff + kp (q - q_m) + kd (dq - dq_m).

    ``implicit`` says how the simulator runs the PD: as the motors' own fast loop (PhysX's
    implicit drives) or, for the walking policy, as torques at the physics rate it trained with.
    """

    q: np.ndarray
    dq: np.ndarray = field(default_factory=lambda: np.zeros(12))
    kp: np.ndarray = field(default_factory=lambda: np.zeros(12))
    kd: np.ndarray = field(default_factory=lambda: np.zeros(12))
    tau_ff: np.ndarray = field(default_factory=lambda: np.zeros(12))
    implicit: bool = True


class SportMode:
    """The sport service: requests in, motor commands and state out.

    Args:
        cfg: sim.yaml's ``sport_mode`` section.
        policy: The walking policy (policy.WalkPolicy or a stand-in with ``reset`` and
            ``targets``).
        default_q: The policy's default pose, which is also the neutral stand.
        decimation: Physics steps per policy step.
    """

    def __init__(self, cfg: dict, policy, default_q: np.ndarray, decimation: int) -> None:
        self.cfg = cfg
        self.policy = policy
        self.default_q = np.asarray(default_q, dtype=float)
        self.decimation = int(decimation)
        self.stand_kp = np.asarray(cfg['stand_kp'], dtype=float)
        self.stand_kd = np.asarray(cfg['stand_kd'], dtype=float)
        self.lying_q = np.tile(cfg['lying_q'], 4).astype(float)
        self.phase = Phase(cfg['initial_phase'])
        self.error_code = 0
        self.speed_level = 1
        self.continuous_move = False
        self.auto_recovery = False
        self.switches: dict[int, object] = {}
        #: The velocity command (vx, vy, vyaw) and when it last came.
        self.velocity = np.zeros(3)
        self.velocity_t_s = -1e9
        self.zero_since_s: float | None = None
        #: Posture target (roll, pitch, yaw, height offset) and where the ramp has got to.
        self.posture_goal = np.zeros(4)
        self.posture = np.zeros(4)
        self.feet_ref = legs.feet_in_base(self.default_q)
        #: A joint-space blend: (from, to, start time, duration), or None.
        self.blend: tuple[np.ndarray, np.ndarray, float, float] | None = None
        self.blend_target_phase: Phase | None = None
        self.steps = 0
        self.walk_targets = self.default_q.copy()
        self.fallen_since_s: float | None = None
        #: Set when a recovery needs the simulator to put the robot back on its feet.
        self.reset_requested = False
        self.last_t_s = 0.0
        self.last_q = self.default_q.copy()
        self.prev_t_s: float | None = None

    # ----------------------------------------------------------------------- requests
    def request(self, api_id: int, parameter: str) -> int:
        """Take one sport API request, as the robot's service would, and return its code.

        Args:
            api_id: The request's API ID.
            parameter: Its JSON parameter (may be empty).
        """
        try:
            params = json.loads(parameter) if parameter.strip() else {}
        except json.JSONDecodeError:
            log.warning('Sport request %d with an unreadable parameter %r', api_id, parameter)
            return STATE_REFUSED
        t_s = self.last_t_s
        if api_id == DAMP:
            self._enter(Phase.DAMP)
        elif api_id == BALANCE_STAND:
            if self.phase in (Phase.DAMP, Phase.LYING, Phase.FALLEN):
                return STATE_REFUSED
            if self.phase in (Phase.STANDING, Phase.WALKING):
                self._to_balance(t_s)
        elif api_id == STOP_MOVE:
            self.velocity[:] = 0.0
            if self.phase == Phase.WALKING:
                self._to_balance(t_s)
        elif api_id == STAND_UP:
            if self.phase in (Phase.FALLEN,):
                return STATE_REFUSED
            self._blend_to(self.default_q, float(self.cfg['stand_up_s']), Phase.STANDING, t_s)
        elif api_id == STAND_DOWN:
            if self.phase in (Phase.FALLEN, Phase.DAMP):
                return STATE_REFUSED
            self._blend_to(self.lying_q, float(self.cfg['stand_down_s']), Phase.LYING, t_s)
        elif api_id == RECOVERY_STAND:
            # Unitree: acts only when the robot is overturned.
            if self.phase != Phase.FALLEN:
                return STATE_REFUSED
            self.reset_requested = True
        elif api_id == MOVE:
            if self.phase not in (Phase.BALANCE, Phase.WALKING):
                return STATE_REFUSED
            limits = np.asarray(self.cfg['move_limits'], dtype=float)
            if self.speed_level < 0:
                limits = limits * float(self.cfg['slow_speed_scale'])
            command = np.array(
                [params.get('x', 0.0), params.get('y', 0.0), params.get('z', 0.0)], dtype=float
            )
            self.velocity = np.clip(command, -limits, limits)
            self.velocity_t_s = t_s
            if self.phase == Phase.BALANCE and np.any(self.velocity != 0.0):
                self._start_walking(t_s)
        elif api_id == EULER:
            if 'data' in params:
                self.switches[api_id] = params['data']
                return OK
            if self.phase != Phase.BALANCE:
                return STATE_REFUSED
            limits = np.asarray(self.cfg['euler_limits'], dtype=float)
            euler = np.array([params.get('x', 0.0), params.get('y', 0.0), params.get('z', 0.0)])
            self.posture_goal[:3] = np.clip(euler, -limits, limits)
        elif api_id == BODY_HEIGHT:
            if self.phase != Phase.BALANCE:
                return STATE_REFUSED
            low, high = self.cfg['body_height_limits']
            self.posture_goal[3] = float(np.clip(params.get('data', 0.0), low, high))
        elif api_id == SPEED_LEVEL:
            self.speed_level = -1 if int(params.get('data', 1)) < 0 else 1
        elif api_id == SWITCH_MOVE_MODE:
            self.continuous_move = bool(params.get('data', False))
        elif api_id == AUTO_RECOVERY_SET:
            self.auto_recovery = bool(params.get('data', False))
        elif api_id in STORED_SWITCHES:
            self.switches[api_id] = params.get('data')
        elif api_id in NOT_SUPPORTED:
            return NOT_IMPLEMENTED
        elif api_id == INTERNAL_NOOP:
            return OK
        else:
            return NOT_IMPLEMENTED
        return OK

    # -------------------------------------------------------------------- transitions
    def _enter(self, phase: Phase) -> None:
        if phase != self.phase:
            log.info('Sport mode: %s -> %s', self.phase.value, phase.value)
        self.phase = phase
        self.blend = None
        self.blend_target_phase = None

    def _blend_to(self, target: np.ndarray, duration_s: float, phase: Phase, t_s: float) -> None:
        start = self.last_q.copy()
        self.blend = (start, np.asarray(target, dtype=float), t_s, max(duration_s, 1e-3))
        self.blend_target_phase = phase

    def _to_balance(self, t_s: float) -> None:
        self.velocity[:] = 0.0
        self.posture_goal[:] = 0.0
        self.posture[:] = 0.0
        self._blend_to(self.default_q, float(self.cfg['blend_s']), Phase.BALANCE, t_s)

    def _start_walking(self, t_s: float) -> None:
        self.policy.reset()
        self.steps = 0
        self.zero_since_s = None
        if np.any(np.abs(self.posture) > 1e-3):
            # From a tilted or lowered stand the body first goes back to neutral.
            self.posture_goal[:] = 0.0
            self.posture[:] = 0.0
            self._blend_to(self.default_q, float(self.cfg['blend_s']), Phase.WALKING, t_s)
        else:
            self._enter(Phase.WALKING)

    # ---------------------------------------------------------------------------- step
    def step(self, state: State) -> Command:
        """Return the motor commands for one physics step.

        Args:
            state: The robot as measured after the last physics step.
        """
        self.last_t_s = state.t_s
        self.last_q = state.q.copy()
        gravity = quat_rotate_inverse(state.quat_wxyz, np.array([0.0, 0.0, -1.0]))
        tilted = gravity[2] > -np.cos(float(self.cfg['fall_tilt']))
        if tilted and self.phase in (Phase.STANDING, Phase.BALANCE, Phase.WALKING):
            log.warning('Sport mode: fallen (gravity in the body frame %s)', np.round(gravity, 2))
            self._enter(Phase.FALLEN)
            self.fallen_since_s = state.t_s
            self.error_code = ERROR_FALLEN
        if self.phase == Phase.FALLEN:
            if (
                self.auto_recovery
                and self.fallen_since_s is not None
                and state.t_s - self.fallen_since_s > float(self.cfg['auto_recovery_s'])
            ):
                self.reset_requested = True
            return self._damp(state)
        if self.blend is not None:
            return self._blend_step(state)
        if self.phase == Phase.DAMP:
            return self._damp(state)
        if self.phase in (Phase.LYING, Phase.STANDING):
            target = self.lying_q if self.phase == Phase.LYING else self.default_q
            return Command(q=target.copy(), kp=self.stand_kp.copy(), kd=self.stand_kd.copy())
        if self.phase == Phase.BALANCE:
            return self._balance_step(state)
        return self._walk_step(state)

    def recovered(self) -> None:
        """Tell the sport mode the simulator has put the robot back on its feet, standing."""
        self.reset_requested = False
        self.error_code = 0
        self.fallen_since_s = None
        self.last_q = self.default_q.copy()
        self.posture[:] = 0.0
        self.posture_goal[:] = 0.0
        self._enter(Phase.BALANCE)

    def _damp(self, state: State) -> Command:
        return Command(q=state.q.copy(), kd=np.full(12, float(self.cfg['damp_kd'])))

    def _blend_step(self, state: State) -> Command:
        start, target, t0_s, duration_s = self.blend
        alpha = min(max((state.t_s - t0_s) / duration_s, 0.0), 1.0)
        # Smoothstep: no jump in velocity at either end (ramp, don't snap).
        alpha = alpha * alpha * (3.0 - 2.0 * alpha)
        q = start + alpha * (target - start)
        if alpha >= 1.0:
            phase = self.blend_target_phase
            self.blend = None
            self.blend_target_phase = None
            self.prev_t_s = None
            self._enter(phase)
        return Command(q=q, kp=self.stand_kp.copy(), kd=self.stand_kd.copy())

    def _balance_step(self, state: State) -> Command:
        dt_s = 0.0 if self.prev_t_s is None else max(state.t_s - self.prev_t_s, 0.0)
        self.prev_t_s = state.t_s
        rates = np.array([self.cfg['euler_rate']] * 3 + [self.cfg['height_rate']], dtype=float)
        delta = np.clip(self.posture_goal - self.posture, -rates * dt_s, rates * dt_s)
        self.posture = self.posture + delta
        roll, pitch, yaw, dz = self.posture
        q = legs.posture_q(self.feet_ref, roll, pitch, yaw, dz)
        return Command(q=q, kp=self.stand_kp.copy(), kd=self.stand_kd.copy())

    def _walk_step(self, state: State) -> Command:
        timeout_s = float(self.cfg['move_timeout_s'])
        if not self.continuous_move and state.t_s - self.velocity_t_s > timeout_s:
            self.velocity[:] = 0.0
        if np.all(self.velocity == 0.0):
            if self.zero_since_s is None:
                self.zero_since_s = state.t_s
            elif state.t_s - self.zero_since_s > float(self.cfg['stop_after_s']):
                self._to_balance(state.t_s)
                return self._blend_step(state)
        else:
            self.zero_since_s = None
        if self.steps % self.decimation == 0:
            self.walk_targets = self.policy.targets(
                gyro_body=state.gyro_body,
                quat_wxyz=state.quat_wxyz,
                command=self.policy_command().astype(np.float32),
                q=state.q,
                dq=state.dq,
            )
        self.steps += 1
        kp = np.full(12, float(self.policy.cfg['kp']))
        kd = np.full(12, float(self.policy.cfg['kd']))
        return Command(q=self.walk_targets.copy(), kp=kp, kd=kd, implicit=False)

    def policy_command(self) -> np.ndarray:
        """Return the policy's command for the Move velocity, through the measured calibration.

        vx, vy and vyaw go through sim.yaml's ``move_calibration``, so the B2 walks at the speed
        asked for, and its yaw trim cancels the policy's drift while walking.
        """
        command = self.velocity.copy()
        calibration = self.cfg.get('move_calibration', {})
        for axis, key in ((0, 'vx'), (1, 'vy'), (2, 'vyaw')):
            table = calibration.get(key)
            if table and command[axis] != 0.0:
                command[axis] = np.interp(command[axis], table['achieved'], table['command'])
        trim = calibration.get('yaw_trim')
        if trim:
            command[2] += np.interp(command[0], trim['vx'], trim['vyaw'])
        return command

    # ------------------------------------------------------------------------ state
    @property
    def mode(self) -> int:
        """SportModeState.mode for the current phase."""
        if self.phase == Phase.DAMP or self.phase == Phase.FALLEN:
            return MODE_DAMPING
        if self.phase == Phase.LYING:
            return MODE_LIE_DOWN
        if self.phase == Phase.STANDING:
            return MODE_JOINT_LOCK
        if self.phase == Phase.WALKING:
            return MODE_LOCOMOTION
        return MODE_EULER if np.any(np.abs(self.posture[:3]) > 1e-3) else MODE_BALANCE
