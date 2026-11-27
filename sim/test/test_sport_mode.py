"""Tests of the B2's leg kinematics, the policy's observation and the simulated sport mode.

Run without Isaac Sim, from sim/: python3 -m pytest test
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import legs  # noqa: E402
import policy  # noqa: E402
import sport_mode as sm  # noqa: E402

CFG = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/sim.yaml').read_text())
DEFAULT_Q = np.asarray(CFG['policy']['default_q'])
UPRIGHT = np.array([1.0, 0.0, 0.0, 0.0])


class StubPolicy:
    """Stands still: returns the default pose, counts its calls."""

    cfg = CFG['policy']

    def __init__(self) -> None:
        self.calls = 0
        self.resets = 0

    def reset(self) -> None:
        self.resets += 1

    def targets(self, **_kwargs) -> np.ndarray:
        self.calls += 1
        return DEFAULT_Q.copy()


def make_mode(phase: str = 'balance') -> tuple[sm.SportMode, StubPolicy]:
    stub = StubPolicy()
    mode = sm.SportMode({**CFG['sport_mode'], 'initial_phase': phase}, stub, DEFAULT_Q,
                        CFG['policy']['decimation'])
    return mode, stub


def state(t_s: float, q: np.ndarray = DEFAULT_Q, quat: np.ndarray = UPRIGHT) -> sm.State:
    return sm.State(t_s=t_s, q=q.copy(), dq=np.zeros(12), quat_wxyz=quat, gyro_body=np.zeros(3))


def run(mode: sm.SportMode, t0_s: float, duration_s: float) -> sm.Command:
    command = None
    for i in range(int(round(duration_s * 200))):
        command = mode.step(state(t0_s + i / 200.0, getattr(command, 'q', DEFAULT_Q)))
    return command


def test_leg_ik_inverts_fk_over_the_workspace():
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = np.array([rng.uniform(-0.5, 0.5), rng.uniform(0.2, 1.4), rng.uniform(-2.4, -0.8)])
        for lateral in legs.HIP_LATERAL[:2]:
            np.testing.assert_allclose(legs.leg_ik(legs.leg_fk(q, lateral), lateral), q, atol=1e-6)


def test_default_pose_stands_at_the_documented_height():
    feet = legs.feet_in_base(DEFAULT_Q)
    height_m = -feet[:, 2].mean() + legs.FOOT_RADIUS_M
    # Unitree: standing height about 0.55 m.
    assert height_m == pytest.approx(0.544, abs=0.01)


def test_neutral_posture_is_the_default_pose():
    q = legs.posture_q(legs.feet_in_base(DEFAULT_Q), 0.0, 0.0, 0.0, 0.0)
    np.testing.assert_allclose(q, DEFAULT_Q, atol=1e-6)


def test_posture_keeps_the_feet_in_place():
    feet_ref = legs.feet_in_base(DEFAULT_Q)
    roll, pitch, yaw, dz = 0.1, -0.25, 0.1, -0.05
    feet_new = legs.feet_in_base(legs.posture_q(feet_ref, roll, pitch, yaw, dz))
    # Back in the reference frame the moved body's feet are where they were.
    world = feet_new @ legs.rotation_rpy(roll, pitch, yaw).T + np.array([0.0, 0.0, dz])
    np.testing.assert_allclose(world, feet_ref, atol=1e-6)


def test_support_margin_is_positive_when_standing():
    assert legs.support_margin(legs.feet_in_base(DEFAULT_Q), np.eye(3)) > 0.05


def test_observation_layout_matches_rl_sar():
    q = DEFAULT_Q + 0.1
    obs = policy.observation(
        CFG['policy'], gyro_body=np.array([1.0, 2.0, 3.0]), quat_wxyz=UPRIGHT,
        command=np.array([0.5, 0.0, 0.2]), q=q, dq=np.ones(12), last_action=np.full(12, 0.3))
    assert obs.shape == (policy.NUM_OBSERVATIONS,)
    np.testing.assert_allclose(obs[:3], [0.25, 0.5, 0.75])
    np.testing.assert_allclose(obs[3:6], [0.0, 0.0, -1.0])
    np.testing.assert_allclose(obs[6:9], [0.5, 0.0, 0.2])
    np.testing.assert_allclose(obs[9:21], 0.1, atol=1e-6)
    np.testing.assert_allclose(obs[21:33], 0.05)
    np.testing.assert_allclose(obs[33:45], 0.3)


def test_projected_gravity_follows_pitch():
    # Nose down by 0.3 rad about y: gravity gets a +x component in the body frame.
    half = 0.15
    quat = np.array([np.cos(half), 0.0, np.sin(half), 0.0])
    g = policy.quat_rotate_inverse(quat, np.array([0.0, 0.0, -1.0]))
    np.testing.assert_allclose(g, [np.sin(0.3), 0.0, -np.cos(0.3)], atol=1e-9)


def test_move_walks_then_times_out_back_to_balance():
    mode, stub = make_mode()
    assert mode.request(sm.MOVE, json.dumps({'x': 0.5, 'y': 0.0, 'z': 0.0})) == sm.OK
    assert mode.phase == sm.Phase.WALKING and mode.mode == sm.MODE_LOCOMOTION
    run(mode, 0.0, 0.5)
    # 100 physics steps at decimation 4.
    assert stub.calls == 25
    # Without continuous mode the robot stops 1 s after the last Move, then stands.
    run(mode, 0.5, 2.5)
    assert mode.phase == sm.Phase.BALANCE


def test_move_is_clamped_to_unitree_limits_and_slowed_by_speed_level():
    mode, _ = make_mode()
    mode.request(sm.MOVE, json.dumps({'x': 3.0, 'y': -2.0, 'z': 5.0}))
    np.testing.assert_allclose(mode.velocity, [0.6, -0.4, 0.8])
    mode.request(sm.SPEED_LEVEL, json.dumps({'data': -1}))
    mode.request(sm.MOVE, json.dumps({'x': 3.0, 'y': 0.0, 'z': 0.0}))
    np.testing.assert_allclose(mode.velocity, [0.3, 0.0, 0.0])


def test_continuous_mode_keeps_walking():
    mode, _ = make_mode()
    mode.request(sm.SWITCH_MOVE_MODE, json.dumps({'data': True}))
    mode.request(sm.MOVE, json.dumps({'x': 0.3}))
    run(mode, 0.0, 3.0)
    assert mode.phase == sm.Phase.WALKING


def test_euler_tilts_only_in_balance_stand_and_ramps():
    mode, _ = make_mode()
    assert mode.request(sm.EULER, json.dumps({'x': 0.0, 'y': -0.3, 'z': 0.0})) == sm.OK
    command = run(mode, 0.0, 0.2)
    # 0.5 rad/s: after 0.2 s the pitch has come 0.1 rad, not all the way.
    assert mode.posture[1] == pytest.approx(-0.1, abs=0.01)
    run(mode, 0.2, 1.0)
    assert mode.posture[1] == pytest.approx(-0.3, abs=1e-6)
    assert mode.mode == sm.MODE_EULER
    assert not np.allclose(command.q, DEFAULT_Q)
    walking, _ = make_mode()
    walking.request(sm.MOVE, json.dumps({'x': 0.3}))
    assert walking.request(sm.EULER, json.dumps({'x': 0.0, 'y': 0.2, 'z': 0.0})) == sm.STATE_REFUSED


def test_euler_and_height_are_clamped():
    mode, _ = make_mode()
    mode.request(sm.EULER, json.dumps({'x': 2.0, 'y': -2.0, 'z': 0.1}))
    np.testing.assert_allclose(mode.posture_goal[:3], [0.6, -0.6, 0.1])
    mode.request(sm.BODY_HEIGHT, json.dumps({'data': -1.0}))
    assert mode.posture_goal[3] == pytest.approx(-0.10)


def test_free_euler_flag_form_is_accepted():
    mode, _ = make_mode()
    assert mode.request(sm.EULER, json.dumps({'data': True})) == sm.OK


def test_stand_down_and_up_blend_between_poses():
    mode, _ = make_mode()
    assert mode.request(sm.STAND_DOWN, '') == sm.OK
    command = run(mode, 0.0, 2.0)
    assert mode.phase == sm.Phase.LYING and mode.mode == sm.MODE_LIE_DOWN
    np.testing.assert_allclose(command.q, np.tile(CFG['sport_mode']['lying_q'], 4))
    assert mode.request(sm.MOVE, json.dumps({'x': 0.3})) == sm.STATE_REFUSED
    mode.request(sm.STAND_UP, '')
    run(mode, 2.0, 2.0)
    assert mode.phase == sm.Phase.STANDING and mode.mode == sm.MODE_JOINT_LOCK
    mode.request(sm.BALANCE_STAND, '')
    run(mode, 4.0, 1.0)
    assert mode.phase == sm.Phase.BALANCE


def test_a_fall_damps_and_recovery_stands_up_again():
    mode, _ = make_mode()
    on_side = np.array([np.cos(0.75), np.sin(0.75), 0.0, 0.0])
    command = mode.step(state(0.0, quat=on_side))
    assert mode.phase == sm.Phase.FALLEN and mode.error_code == sm.ERROR_FALLEN
    assert np.all(command.kp == 0.0)
    assert mode.request(sm.RECOVERY_STAND, '') == sm.OK and mode.reset_requested
    mode.recovered()
    assert mode.phase == sm.Phase.BALANCE and mode.error_code == 0


def test_unsupported_calls_say_so():
    mode, _ = make_mode()
    assert mode.request(sm.HAND_STAND, json.dumps({'data': True})) == sm.NOT_IMPLEMENTED
    assert mode.request(9999, '') == sm.NOT_IMPLEMENTED


def test_damp_releases_the_joints():
    mode, _ = make_mode()
    mode.request(sm.DAMP, '')
    command = mode.step(state(0.0))
    assert mode.mode == sm.MODE_DAMPING and np.all(command.kp == 0.0) and np.all(command.kd > 0)


def test_walking_runs_explicit_and_standing_implicit():
    mode, _ = make_mode()
    standing = mode.step(state(0.0))
    mode.request(sm.MOVE, '{"x": 0.3}')
    walking = run(mode, 0.0, 0.1)
    assert standing.implicit and not walking.implicit


def test_move_speed_maps_through_the_calibration():
    mode, _ = make_mode()
    mode.cfg = {**mode.cfg, 'move_calibration': {
        'vx': {'achieved': [0.0, 0.46], 'command': [0.0, 0.5]},
        'vyaw': {'achieved': [0.0, 0.372], 'command': [0.0, 0.6]}}}
    mode.velocity = np.array([0.46, 0.2, 0.372])
    np.testing.assert_allclose(mode.policy_command(), [0.5, 0.2, 0.6])
    mode.velocity = np.zeros(3)
    np.testing.assert_allclose(mode.policy_command(), [0.0, 0.0, 0.0])
    mode.cfg['move_calibration']['yaw_trim'] = {'vx': [0.0, 0.5], 'vyaw': [0.0, -0.1]}
    mode.velocity = np.array([0.46, 0.0, 0.0])
    np.testing.assert_allclose(mode.policy_command(), [0.5, 0.0, -0.1])


def test_sdk_keep_alive_is_answered_ok():
    mode, _ = make_mode()
    assert mode.request(sm.INTERNAL_NOOP, '') == sm.OK
