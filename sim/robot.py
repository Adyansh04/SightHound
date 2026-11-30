"""The B2's URDF in Isaac Sim: cleaning it for the importer, frames in it, its cached USD import.

The B2 is a floating base whose joints take torques: the importer's
drives get zero stiffness and damping, and the physics step applies Unitree's motor law itself
(simulator.py). The URDF helpers need only NumPy and the standard library, so the tests import
them without Isaac Sim. Lengths in metres, angles in radians.
"""

from __future__ import annotations

import hashlib
import logging
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

log = logging.getLogger('sim.robot')

#: How the URDF is imported: part of the cache key, so a change re-imports the robot. Fixed
#: joints stay (merging them would fold the sensor frames into the trunk's body anyway).
IMPORT_SETTINGS = {'merge_fixed_joints': True, 'fix_base': False, 'joint_drive_type': 'force'}
KEEP_CONVERSIONS = 3
ISAAC_VERSION_FILE = Path('/isaac-sim/VERSION')


def clean_urdf(xml: str) -> str:
    """Return the URDF without ros2_control, gazebo and transmission elements."""
    root = ET.fromstring(xml)
    for element in list(root):
        if element.tag in ('ros2_control', 'gazebo', 'transmission'):
            root.remove(element)
    return ET.tostring(root, encoding='unicode')


def pose_matrix(xyz_m, rpy_rad) -> np.ndarray:
    """Return the 4 x 4 transform of a position (m) and URDF roll, pitch, yaw (radians)."""
    roll, pitch, yaw = rpy_rad
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    T[:3, 3] = xyz_m
    return T


def origin_matrix(element: ET.Element) -> np.ndarray:
    """Return the 4 x 4 transform of an element's ``origin`` (identity without one)."""
    origin = element.find('origin')
    attrs = origin.attrib if origin is not None else {}
    return pose_matrix(
        [float(v) for v in attrs.get('xyz', '0 0 0').split()],
        [float(v) for v in attrs.get('rpy', '0 0 0').split()],
    )


def frame_in_body(xml: str, frame: str) -> tuple[str, np.ndarray]:
    """Return the link a frame is merged into by the import, and the frame's transform in it."""
    joints = {j.find('child').get('link'): j for j in ET.fromstring(xml).findall('joint')}
    T = np.eye(4)
    link = frame
    while link in joints and joints[link].get('type') == 'fixed':
        T = origin_matrix(joints[link]) @ T
        link = joints[link].find('parent').get('link')
    return link, T


def _mesh_digest(xml: str, packages: dict[str, str]) -> str:
    """Return a digest of the mesh files a URDF references, by path and content."""
    digest = hashlib.sha1()
    for mesh in sorted({m.get('filename') for m in ET.fromstring(xml).iter('mesh')}):
        path = mesh
        for name, root in packages.items():
            path = path.replace(f'package://{name}', root)
        digest.update(mesh.encode())
        if Path(path).is_file():
            digest.update(hashlib.sha1(Path(path).read_bytes()).digest())
    return digest.hexdigest()


def prune_cache(cache: Path, keep: int) -> None:
    """Delete all but the newest ``keep`` finished conversions in the cache."""
    finished = sorted(
        (d for d in cache.iterdir() if (d / 'done').is_file()),
        key=lambda d: (d / 'done').stat().st_mtime,
        reverse=True,
    )
    for old in finished[keep:]:
        log.info('Removing the old conversion %s', old)
        shutil.rmtree(old, ignore_errors=True)


def import_robot(urdf_path: Path, cache: Path, packages: dict[str, str]) -> tuple[str, str]:
    """Return the robot's USD and its URDF text, converting the URDF when needed.

    A conversion is reused while the URDF, the meshes, the import settings, the package paths and
    the Isaac Sim version stay the same; one cut off before it finished (no ``done`` marker) is
    redone.

    Args:
        urdf_path: The URDF.
        cache: Directory of the conversions.
        packages: ROS package names and the directories their ``package://`` URLs resolve to.

    Returns:
        The path of the USD to reference, and the URDF text.
    """
    xml = urdf_path.read_text()
    clean = clean_urdf(xml)
    name = ET.fromstring(xml).get('name')
    version = ISAAC_VERSION_FILE.read_text().strip() if ISAAC_VERSION_FILE.is_file() else ''
    key = hashlib.sha1(
        (
            clean + repr(IMPORT_SETTINGS) + repr(packages) + version + _mesh_digest(clean, packages)
        ).encode()
    ).hexdigest()[:12]
    usd, done = cache / key / name / f'{name}.usda', cache / key / 'done'
    if usd.exists() and done.exists():
        return str(usd), xml
    (cache / key).mkdir(parents=True, exist_ok=True)
    clean_path = cache / key / f'{name}.urdf'
    clean_path.write_text(clean)

    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    for ext in (
        'omni.scene.optimizer.core',
        'isaacsim.robot.schema',
        'isaacsim.asset.importer.urdf',
    ):
        manager.set_extension_enabled_immediate(ext, True)
    from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig

    log.info('Converting the robot URDF to USD in %s', cache / key)
    URDFImporter(
        URDFImporterConfig(
            urdf_path=str(clean_path),
            usd_path=str(cache / key),
            ros_package_paths=[{'name': n, 'path': p} for n, p in packages.items()],
            joint_target_type='none',
            override_joint_stiffness=0.0,
            override_joint_damping=0.0,
            **IMPORT_SETTINGS,
        )
    ).import_urdf()
    done.write_text(key)
    prune_cache(cache, KEEP_CONVERSIONS)
    return str(usd), xml
