"""rl_sar's B2 walking policy (trained with robot_lab in Isaac Lab), run with ONNX Runtime.

The observation and action layout are rl_sar's for ``b2/robot_lab`` (sim.yaml's ``policy``
section): angular velocity in the body frame, gravity in the body frame, the velocity command,
joint offsets from the default pose, joint velocities and the last action, 45 values; the 12
actions are joint offsets around the default pose. Sim-only, so Python.
"""

from __future__ import annotations

import numpy as np

NUM_OBSERVATIONS = 45
NUM_ACTIONS = 12


def quat_rotate_inverse(quat_wxyz: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Return a world vector in the body frame of the rotation quat (w, x, y, z)."""
    w, x, y, z = quat_wxyz
    q_vec = np.array([x, y, z])
    return v * (2.0 * w * w - 1.0) - np.cross(q_vec, v) * w * 2.0 + q_vec * (2.0 * float(q_vec @ v))


def observation(
    cfg: dict,
    *,
    gyro_body: np.ndarray,
    quat_wxyz: np.ndarray,
    command: np.ndarray,
    q: np.ndarray,
    dq: np.ndarray,
    last_action: np.ndarray,
) -> np.ndarray:
    """Return the policy's 45 observations, clipped as rl_sar clips them.

    Args:
        cfg: sim.yaml's ``policy`` section.
        gyro_body: Angular velocity in the body frame, rad/s.
        quat_wxyz: The body's orientation in the world.
        command: vx, vy (m/s) and yaw rate (rad/s).
        q: Joint angles in Unitree's order.
        dq: Joint velocities, rad/s.
        last_action: The policy's previous action.
    """
    obs = np.concatenate(
        [
            gyro_body * cfg['ang_vel_scale'],
            quat_rotate_inverse(quat_wxyz, np.array([0.0, 0.0, -1.0])),
            command,
            (q - np.asarray(cfg['default_q'])) * cfg['dof_pos_scale'],
            dq * cfg['dof_vel_scale'],
            last_action,
        ]
    ).astype(np.float32)
    return np.clip(obs, -cfg['clip_obs'], cfg['clip_obs'])


class WalkPolicy:
    """The walking policy: observations in, joint position targets out.

    Args:
        cfg: sim.yaml's ``policy`` section.
        session: An ONNX Runtime session of the policy; built from ``cfg['model']`` when None
            (tests pass a stand-in).
    """

    def __init__(self, cfg: dict, session=None) -> None:
        self.cfg = cfg
        if session is None:
            import onnxruntime

            options = onnxruntime.SessionOptions()
            # One thread: the physics callback waits for it, and threads would only contend.
            options.intra_op_num_threads = 1
            options.inter_op_num_threads = 1
            session = onnxruntime.InferenceSession(
                cfg['model'], options, providers=['CPUExecutionProvider']
            )
        self.session = session
        self.input_name = session.get_inputs()[0].name
        self.default_q = np.asarray(cfg['default_q'], dtype=float)
        self.scale = np.asarray(cfg['action_scale'], dtype=float)
        self.last_action = np.zeros(NUM_ACTIONS, dtype=np.float32)

    def reset(self) -> None:
        """Forget the last action: the next step starts as from the default pose."""
        self.last_action[:] = 0.0

    def targets(
        self,
        *,
        gyro_body: np.ndarray,
        quat_wxyz: np.ndarray,
        command: np.ndarray,
        q: np.ndarray,
        dq: np.ndarray,
    ) -> np.ndarray:
        """Run the policy once and return the 12 joint position targets."""
        obs = observation(
            self.cfg,
            gyro_body=gyro_body,
            quat_wxyz=quat_wxyz,
            command=command,
            q=q,
            dq=dq,
            last_action=self.last_action,
        )
        action = self.session.run(None, {self.input_name: obs[None, :]})[0][0]
        action = np.clip(action, -self.cfg['clip_actions'], self.cfg['clip_actions'])
        self.last_action = action.astype(np.float32)
        return self.default_q + self.scale * action
