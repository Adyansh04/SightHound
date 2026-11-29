"""The static transforms the description launch publishes match the sensor profile."""

import importlib.util
from pathlib import Path

import pytest
import yaml

pytest.importorskip('launch_ros')

PACKAGE = Path(__file__).resolve().parents[1]
SENSORS = yaml.safe_load((PACKAGE / 'config' / 'sensors.yaml').read_text())['sensors']


def load_launch():
    """Import the launch file, which is not on the import path."""
    spec = importlib.util.spec_from_file_location(
        'description_launch', PACKAGE / 'launch' / 'description.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


MOUNTS = {m['name']: m for m in load_launch().mounts(SENSORS)}


def test_the_lidar_mount_is_the_profiles_offset_whatever_the_cameras_say() -> None:
    lidar = MOUNTS['lidar_mount']
    assert lidar['xyz_m'] == SENSORS['lidar']['mount_offset_m']
    assert (lidar['parent'], lidar['child']) == (
        SENSORS['lidar']['frame'],
        SENSORS['lidar']['frame_id'],
    )


def test_each_camera_with_an_optical_entry_sits_at_its_profiles_pose() -> None:
    cameras = SENSORS['cameras'] + SENSORS.get('sim_cameras', [])
    with_optical = [c for c in cameras if c.get('optical')]
    assert with_optical
    for camera in with_optical:
        mount = MOUNTS[f'{camera["name"]}_mount']
        assert mount['xyz_m'] == camera['optical']['xyz_m']
        assert mount['child'] == camera['optical']['frame']
        assert mount['sim_only']


def test_every_camera_has_one_mount() -> None:
    cameras = SENSORS['cameras'] + SENSORS.get('sim_cameras', [])
    assert len(MOUNTS) == len(cameras) + 1
