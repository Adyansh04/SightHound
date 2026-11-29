"""The recording launch's topics follow config/record.yaml and the sensor profile."""

import importlib.util
from pathlib import Path

import pytest
import yaml

pytest.importorskip('launch_ros')
pytest.importorskip('ament_index_python')

PACKAGE = Path(__file__).resolve().parents[1]
RECORD = yaml.safe_load((PACKAGE / 'config' / 'record.yaml').read_text())
SENSORS = yaml.safe_load(
    (PACKAGE.parent / 'sighthound_description' / 'config' / 'sensors.yaml').read_text()
)['sensors']


def load_launch():
    """Import the launch file, which is not on the import path."""
    spec = importlib.util.spec_from_file_location(
        'record_launch', PACKAGE / 'launch' / 'record.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


LAUNCH = load_launch()


def test_gait_records_the_motion_group_alone() -> None:
    assert LAUNCH.topics(RECORD, SENSORS, 'gait', []) == list(
        dict.fromkeys(RECORD['groups']['motion'])
    )


def test_mapping_adds_the_lidar_topics() -> None:
    topics = LAUNCH.topics(RECORD, SENSORS, 'mapping', [])
    assert SENSORS['lidar']['topic'] in topics and '/lidar/points' in topics


def test_cameras_limit_the_camera_topics() -> None:
    first = SENSORS['cameras'][0]
    topics = LAUNCH.topics(RECORD, SENSORS, 'sensors', [first['name']])
    assert f'{first["namespace"]}/color/image_raw' in topics
    for other in SENSORS['cameras'][1:]:
        assert f'{other["namespace"]}/color/image_raw' not in topics


def test_an_unknown_profile_or_camera_is_an_error() -> None:
    with pytest.raises(RuntimeError):
        LAUNCH.topics(RECORD, SENSORS, 'nope', [])
    with pytest.raises(RuntimeError):
        LAUNCH.topics(RECORD, SENSORS, 'gait', ['nope'])
