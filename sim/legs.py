"""The B2's leg kinematics: forward and inverse kinematics of its four 3-joint legs.

Geometry from the B2's URDF (robot_lab's b2_description): hips 0.3285 m forward or back and 0.072 m
to the side of the base origin, the thigh joint 0.11973 m further out, thigh and calf 0.35 m each.
Joint order FR, FL, RR, RL, each hip (about x), thigh and calf (about y), as Unitree's motors.
Pure NumPy, so the tests run without Isaac Sim. Lengths in metres, angles in radians, positions in
the base frame (x forward, y left, z up).
"""

from __future__ import annotations

import numpy as np

LEGS = ('FR', 'FL', 'RR', 'RL')
JOINT_NAMES = tuple(f'{leg}_{part}_joint' for leg in LEGS for part in ('hip', 'thigh', 'calf'))
#: Hip joints in the base frame.
HIP_ORIGINS = np.array(
    [[0.3285, -0.072, 0.0], [0.3285, 0.072, 0.0], [-0.3285, -0.072, 0.0], [-0.3285, 0.072, 0.0]]
)
#: The thigh joint's sideways offset from the hip joint (left legs outwards along +y).
HIP_LATERAL = np.array([-0.11973, 0.11973, -0.11973, 0.11973])
THIGH_M = 0.35
CALF_M = 0.35
FOOT_RADIUS_M = 0.032
#: Joint limits from the URDF (hip, thigh, calf), radians.
LOWER = np.tile([-0.87, -0.94, -2.82], 4)
UPPER = np.tile([0.87, 4.69, -0.43], 4)
#: Keeps the knee off full stretch, where the inverse kinematics loses a solution.
MAX_REACH_FRACTION = 0.98


def rotation_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return the rotation Rz(yaw) Ry(pitch) Rx(roll) (positive pitch tips the nose down)."""
    cr, sr, cp, sp, cy, sy = (
        np.cos(roll),
        np.sin(roll),
        np.cos(pitch),
        np.sin(pitch),
        np.cos(yaw),
        np.sin(yaw),
    )
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def leg_fk(q: np.ndarray, lateral: float) -> np.ndarray:
    """Return a foot's centre relative to its hip joint for the leg's joint angles (hip, thigh,
    calf).

    Args:
        q: The leg's three joint angles.
        lateral: The thigh joint's sideways offset (``HIP_LATERAL`` of the leg).
    """
    hip, thigh, calf = q
    x = -THIGH_M * np.sin(thigh) - CALF_M * np.sin(thigh + calf)
    z = -THIGH_M * np.cos(thigh) - CALF_M * np.cos(thigh + calf)
    return np.array(
        [
            x,
            lateral * np.cos(hip) - z * np.sin(hip),
            lateral * np.sin(hip) + z * np.cos(hip),
        ]
    )


def leg_ik(p: np.ndarray, lateral: float) -> np.ndarray:
    """Return the leg's joint angles that put its foot centre at p, relative to the hip joint.

    The knee bends backwards (calf angle negative), as the B2's. A point out of reach is pulled
    in along its direction to just inside the reach.

    Args:
        p: The foot centre relative to the hip joint, in the base frame.
        lateral: The thigh joint's sideways offset (``HIP_LATERAL`` of the leg).
    """
    px, py, pz = p
    # In the hip's y-z plane the foot lies `lateral` sideways of the leg plane.
    yz_sq = max(py * py + pz * pz - lateral * lateral, 1e-9)
    z_leg = -np.sqrt(yz_sq)
    hip = np.arctan2(pz, py) - np.arctan2(z_leg, lateral)
    reach = np.hypot(px, z_leg)
    max_reach = MAX_REACH_FRACTION * (THIGH_M + CALF_M)
    if reach > max_reach:
        px, z_leg = px * max_reach / reach, z_leg * max_reach / reach
        reach = max_reach
    cos_calf = (reach * reach - THIGH_M**2 - CALF_M**2) / (2.0 * THIGH_M * CALF_M)
    calf = -np.arccos(np.clip(cos_calf, -1.0, 1.0))
    offset = np.arctan2(CALF_M * np.sin(calf), THIGH_M + CALF_M * np.cos(calf))
    thigh = np.arctan2(-px, -z_leg) - offset
    return np.array([np.arctan2(np.sin(hip), np.cos(hip)), thigh, calf])


def feet_in_base(q: np.ndarray) -> np.ndarray:
    """Return the four foot centres in the base frame (4 x 3) for the 12 joint angles."""
    return np.array(
        [HIP_ORIGINS[i] + leg_fk(q[3 * i : 3 * i + 3], HIP_LATERAL[i]) for i in range(4)]
    )


def posture_q(feet_ref: np.ndarray, roll: float, pitch: float, yaw: float, dz: float) -> np.ndarray:
    """Return the joint angles that tilt and raise the body while the feet stay where they are.

    Args:
        feet_ref: The foot centres in the base frame of the reference pose (4 x 3).
        roll: Body roll from the reference pose.
        pitch: Body pitch from the reference pose (positive tips the nose down).
        yaw: Body yaw from the reference pose.
        dz: Body height change from the reference pose (positive raises the body).

    Returns:
        12 joint angles, clamped to the joint limits.
    """
    rotation = rotation_rpy(roll, pitch, yaw)
    # The feet stay put: in the moved body's frame they sit at R^T (f - t).
    feet = (feet_ref - np.array([0.0, 0.0, dz])) @ rotation
    q = np.concatenate([leg_ik(feet[i] - HIP_ORIGINS[i], HIP_LATERAL[i]) for i in range(4)])
    return np.clip(q, LOWER, UPPER)


def support_margin(feet_base: np.ndarray, rotation: np.ndarray) -> float:
    """Return how far the base origin's ground projection lies inside the feet's polygon, metres.

    The base origin stands in for the centre of mass (the B2's trunk carries most of it).
    Negative when it lies outside.

    Args:
        feet_base: The foot centres in the base frame (4 x 3), in the order FR, FL, RR, RL.
        rotation: The base's rotation relative to the ground frame.
    """
    feet = (feet_base @ rotation.T)[:, :2]
    # FR, FL, RR, RL as a polygon around the body: FR, FL, RL, RR.
    polygon = feet[[0, 1, 3, 2]]
    margins = []
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0), strict=True):
        edge = b - a
        normal = np.array([edge[1], -edge[0]]) / max(np.linalg.norm(edge), 1e-9)
        margins.append(-float(normal @ (np.zeros(2) - a)))
    # The polygon runs counter-clockwise, so inside means every margin positive.
    return min(margins)
