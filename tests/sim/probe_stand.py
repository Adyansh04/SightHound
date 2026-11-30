"""Puts the imported B2 on a plain floor under the simulator's motor law and prints what happens:
the joints' physics properties, then trunk height, pitch, joint angles and torques while the
stand gains hold the default pose. A check of sim/robot.py and the motor law without the world,
sensors or ROS.

    /isaac-sim/python.sh tests/sim/probe_stand.py
"""

import sys

sys.path.insert(0, '/sighthound/sim')

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp(
    {
        'headless': True,
        'extra_args': [
            '--/exts/isaacsim.core.simulation_manager/default_engine=physx',
            '--/exts/isaacsim.physics.newton/auto_switch_on_startup=false',
        ],
    }
)

from pathlib import Path  # noqa: E402

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import legs  # noqa: E402
import numpy as np  # noqa: E402
import omni.physics.tensors as tensors  # noqa: E402
import omni.usd  # noqa: E402
import robot  # noqa: E402
import yaml  # noqa: E402
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdPhysics  # noqa: E402

cfg = yaml.safe_load(Path('/sighthound/sim/config/sim.yaml').read_text())
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
floor = UsdGeom.Cube.Define(stage, Sdf.Path('/World/Floor'))
floor.CreateSizeAttr(1.0)
UsdGeom.XformCommonAPI(floor).SetTranslate(Gf.Vec3d(0, 0, -0.05))
UsdGeom.XformCommonAPI(floor).SetScale(Gf.Vec3f(20, 20, 0.1))
UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
r = cfg['robot']
usd, _ = robot.import_robot(Path(r['urdf']), Path(r['usd_cache']), r['packages'])
prim = stage.DefinePrim(Sdf.Path('/World/B2'), 'Xform')
prim.GetReferences().AddReference(usd)
if 'Physics' in prim.GetVariantSets().GetNames():
    prim.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx')
UsdGeom.XformCommonAPI(prim).SetTranslate(Gf.Vec3d(0, 0, float(r['start_height'])))
app.update()
for joint in stage.Traverse():
    if joint.GetName() in ('FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint'):
        print(
            'JOINT',
            joint.GetPath(),
            joint.GetTypeName(),
            {
                a.GetName(): a.Get()
                for a in joint.GetAttributes()
                if any(
                    k in a.GetName()
                    for k in (
                        'drive',
                        'Limit',
                        'limit',
                        'armature',
                        'friction',
                        'axis',
                        'maxJointVelocity',
                    )
                )
            },
        )
root = next(str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
print('ROOT', root)

pcfg, scfg = cfg['policy'], cfg['sport_mode']
default_q = np.asarray(pcfg['default_q'], dtype=float)
# Argument stand: the stand gains hold the default pose; policy: the walking policy, standing
# for 3 s, then walking at 0.5 m/s.
MODE = sys.argv[1] if len(sys.argv) > 1 else 'stand'
if MODE in ('policy', 'switch', 'track', 'strafe'):
    # switch: the stiff stand on implicit drives for 1 s, then zero gains and the policy.
    from policy import WalkPolicy, quat_rotate_inverse  # noqa: F401

    walk = WalkPolicy(pcfg)
    kp, kd = np.full(12, float(pcfg['kp'])), np.full(12, float(pcfg['kd']))
elif MODE == 'stiff':
    # The stand gains on PhysX's implicit drives; the trunk pitches -0.3 rad at 2 s and +0.3 rad
    # at 5 s through the posture IK, feet planted.
    kp, kd = np.asarray(scfg['stand_kp'], dtype=float), np.asarray(scfg['stand_kd'], dtype=float)
    feet_ref = legs.feet_in_base(default_q)
else:
    kp, kd = np.asarray(scfg['stand_kp'], dtype=float), np.asarray(scfg['stand_kd'], dtype=float)
limits = np.asarray(r['torque_limits'], dtype=float)
state = {'view': None, 'steps': 0, 'target': default_q.copy()}
print('MODE', MODE)
TRACK = [
    (0.5, 0, 0),
    (0.5, 0, -0.1),
    (0.5, 0, -0.2),
    (0.5, 0, -0.3),
    (0.6, 0, -0.15),
    (0.6, 0, -0.25),
    (0.8, 0, -0.15),
    (0.8, 0, -0.25),
    (0.4, 0, -0.2),
    (-0.5, 0, 0.1),
]
#: strafe: sideways commands, alone and mixed with walking and turning.
if MODE == 'strafe':
    TRACK = [
        (0, v, 0)
        for v in (
            0.3,
            -0.3,
            0.45,
            -0.45,
            0.5,
            -0.5,
            0.55,
            -0.55,
            0.6,
            -0.6,
            0.7,
            -0.7,
            0.8,
            -0.8,
            1.0,
            -1.0,
        )
    ] + [(0.4, 0.5, 0), (0.4, -0.5, 0), (0, 0.5, 0.4)]


def on_step(_dt, _context) -> None:
    if state['view'] is None:
        sim_view = tensors.create_simulation_view(
            'numpy', stage_id=omni.usd.get_context().get_stage_id(), backend='physx'
        )
        sim_view.set_subspace_roots('/')
        view = sim_view.create_articulation_view(root)
        names = list(view.shared_metatype.dof_names)
        state.update(
            view=view,
            sim_view=sim_view,
            index=np.array([names.index(n) for n in legs.JOINT_NAMES]),
            n=len(names),
        )
        print('DOFS', names)
        for getter in (
            'get_dof_stiffnesses',
            'get_dof_dampings',
            'get_dof_max_forces',
            'get_dof_armatures',
            'get_dof_friction_coefficients',
            'get_dof_limits',
            'get_masses',
            'get_dof_max_velocities',
        ):
            try:
                value = np.asarray(getattr(view, getter)())
                print('PROP', getter, value.shape, np.round(value[0], 3).tolist())
            except Exception as error:  # noqa: BLE001 - a probe reports what it cannot read
                print('PROP', getter, 'failed:', error)
        if len(sys.argv) > 2 and sys.argv[2] == 'free':
            # Lift PhysX's joint speed cap (the URDF's 23 and 14 rad/s).
            view.set_dof_max_velocities(
                np.full((1, len(names)), 100.0, dtype=np.float32), np.array([0], dtype=np.int32)
            )
            print('FREE max velocities', view.get_dof_max_velocities()[0].tolist())
        q0 = np.zeros((1, len(names)), dtype=np.float32)
        q0[0, state['index']] = default_q
        view.set_dof_positions(q0, np.array([0], dtype=np.int32))
        if MODE in ('stiff', 'switch'):
            gains = np.zeros((2, 1, len(names)), dtype=np.float32)
            stand = np.asarray(scfg['stand_kp']), np.asarray(scfg['stand_kd'])
            gains[0, 0, state['index']], gains[1, 0, state['index']] = stand
            view.set_dof_stiffnesses(gains[0], np.array([0], dtype=np.int32))
            view.set_dof_dampings(gains[1], np.array([0], dtype=np.int32))
    view, index = state['view'], state['index']
    q = view.get_dof_positions()[0][index].astype(float)
    dq = view.get_dof_velocities()[0][index].astype(float)
    if MODE == 'switch' and state['steps'] == 200:
        zeros = np.zeros((1, state['n']), dtype=np.float32)
        view.set_dof_stiffnesses(zeros, np.array([0], dtype=np.int32))
        view.set_dof_dampings(zeros, np.array([0], dtype=np.int32))
        print('SWITCH stiffness now', np.round(view.get_dof_stiffnesses()[0], 1).tolist())
    if MODE == 'switch' and state['steps'] < 200:
        target = np.zeros((1, state['n']), dtype=np.float32)
        target[0, index] = default_q
        view.set_dof_position_targets(target, np.array([0], dtype=np.int32))
        view.set_dof_actuation_forces(
            np.zeros((1, state['n']), dtype=np.float32), np.array([0], dtype=np.int32)
        )
        state['steps'] += 1
        return
    if (
        MODE in ('policy', 'switch', 'track', 'strafe')
        and state['steps'] % int(pcfg['decimation']) == 0
    ):
        pose = view.get_root_transforms()[0]
        quat = np.array([pose[6], pose[3], pose[4], pose[5]], dtype=float)
        ang = view.get_root_velocities()[0][3:].astype(float)
        gyro = quat_rotate_inverse(quat, ang)
        if MODE in ('track', 'strafe'):
            # 3 s per command (vx, vy, vyaw); the speed is measured over its last 2 s.
            segment = min(state['steps'] // 600, len(TRACK) - 1)
            command = np.array(TRACK[segment], dtype=np.float32)
        else:
            command = np.array(
                [0.5 if state['steps'] >= (300 if MODE == 'switch' else 600) else 0.0, 0.0, 0.0],
                dtype=np.float32,
            )
        state['target'] = walk.targets(gyro_body=gyro, quat_wxyz=quat, command=command, q=q, dq=dq)
    tau = np.clip(kp * (state['target'] - q) - kd * dq, -limits, limits)
    forces = np.zeros((1, state['n']), dtype=np.float32)
    if MODE == 'stiff':
        t_s = state['steps'] / 200.0
        pitch_goal = -0.3 if 2.0 <= t_s < 5.0 else (0.3 if t_s >= 5.0 else 0.0)
        state['pitch'] = state.get('pitch', 0.0) + np.clip(
            pitch_goal - state.get('pitch', 0.0), -0.5 / 200, 0.5 / 200
        )
        target = np.zeros((1, state['n']), dtype=np.float32)
        target[0, index] = legs.posture_q(feet_ref, 0.0, state['pitch'], 0.0, 0.0)
        view.set_dof_position_targets(target, np.array([0], dtype=np.int32))
    else:
        forces[0, index] = tau
    view.set_dof_actuation_forces(forces, np.array([0], dtype=np.int32))
    state['dq_max'] = np.maximum(state.get('dq_max', np.zeros(12)), np.abs(dq))
    if MODE in ('track', 'strafe') and state['steps'] % 600 in (200, 599):
        pose = view.get_root_transforms()[0]
        yaw = np.arctan2(
            2 * (pose[6] * pose[5] + pose[3] * pose[4]), 1 - 2 * (pose[4] ** 2 + pose[5] ** 2)
        )
        if state['steps'] % 600 == 200:
            state['mark'] = (pose[:2].copy(), yaw, state['steps'])
        else:
            xy0, yaw0, s0 = state['mark']
            dt = (state['steps'] - s0) / 200.0
            dyaw = np.arctan2(np.sin(yaw - yaw0), np.cos(yaw - yaw0))
            c = np.cos(yaw0)
            d = pose[:2] - xy0
            fwd, left = c * d[0] + np.sin(yaw0) * d[1], -np.sin(yaw0) * d[0] + c * d[1]
            print(
                f'TRACK cmd {TRACK[state["steps"] // 600]} vx {fwd / dt:+.3f} vy {left / dt:+.3f} '
                f'm/s yaw rate {dyaw / dt:.3f} rad/s dq_max {np.round(state["dq_max"], 1).tolist()}'
            )
            state['dq_max'] = np.zeros(12)
    if state['steps'] % 40 == 0 and MODE not in ('track', 'strafe'):
        pose = view.get_root_transforms()[0]
        w, x, y, z = pose[6], pose[3], pose[4], pose[5]
        pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
        roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        print(
            f'T {state["steps"] / 200:5.2f}s xy {np.round(pose[:2], 2).tolist()} z {pose[2]:.3f} '
            f'roll {roll:+.3f} pitch {pitch:+.3f} '
            f'q {np.round(q, 2).tolist()} tau {np.round(tau, 0).tolist()}'
        )
        if state['steps'] in (0, 40):
            # Feet in the trunk frame: the simulator's calf bodies against legs.feet_in_base.
            links = list(view.shared_metatype.link_names)
            tf = view.get_link_transforms()[0]
            base = tf[links.index('base_link')]

            def rot(quat_xyzw):
                qx, qy, qz, qw = quat_xyzw
                return np.array(
                    [
                        [
                            1 - 2 * (qy * qy + qz * qz),
                            2 * (qx * qy - qw * qz),
                            2 * (qx * qz + qw * qy),
                        ],
                        [
                            2 * (qx * qy + qw * qz),
                            1 - 2 * (qx * qx + qz * qz),
                            2 * (qy * qz - qw * qx),
                        ],
                        [
                            2 * (qx * qz - qw * qy),
                            2 * (qy * qz + qw * qx),
                            1 - 2 * (qx * qx + qy * qy),
                        ],
                    ]
                )

            rb = rot(base[3:])
            for k, leg in enumerate(('FR', 'FL', 'RR', 'RL')):
                calf = tf[links.index(f'{leg}_calf')]
                foot_world = calf[:3] + rot(calf[3:]) @ np.array([0.0, 0.0, -0.35])
                sim_foot = rb.T @ (foot_world - base[:3])
                print(
                    f'FOOT {leg} sim {np.round(sim_foot, 3).tolist()} '
                    f'fk {np.round(legs.feet_in_base(q)[k], 3).tolist()}'
                )
    state['steps'] += 1


SimulationManager.setup_simulation(dt=1.0 / 200.0, device='cpu')
SimulationManager.register_callback(on_step, event=SimulationEvent.PHYSICS_POST_STEP)
app_utils.play()
steps = {
    'policy': 1400,
    'stiff': 1400,
    'switch': 1400,
    'track': 600 * len(TRACK),
    'strafe': 600 * len(TRACK),
}.get(MODE, 800)
while state['steps'] < steps and app.is_running():
    app.update()
print('PROBE DONE')
app.close()
