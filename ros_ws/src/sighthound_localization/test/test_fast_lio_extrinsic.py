"""FAST-LIO's lidar-in-IMU extrinsic matches the URDF and the sensor profile's mount offset.

Python because it only compares two YAML files and a URDF.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

SRC = Path(__file__).resolve().parents[2]
DESCRIPTION = SRC / 'sighthound_description'


def joint_xyz(urdf: ET.Element, child: str) -> np.ndarray:
    for joint in urdf.findall('joint'):
        if joint.find('child').get('link') == child:
            assert joint.find('parent').get('link') == 'base_link'
            assert joint.find('origin').get('rpy', '0 0 0').split() == ['0', '0', '0']
            return np.array([float(v) for v in joint.find('origin').get('xyz').split()])
    raise AssertionError(f'No joint to {child} in the URDF')


def test_extrinsic_is_the_lidar_emitter_in_the_imu_frame():
    urdf = ET.parse(DESCRIPTION / 'urdf' / 'b2.urdf').getroot()
    sensors = yaml.safe_load((DESCRIPTION / 'config' / 'sensors.yaml').read_text())['sensors']
    lio = yaml.safe_load((SRC / 'sighthound_localization' / 'config' / 'fast_lio_helios.yaml')
                         .read_text())['/**']['ros__parameters']['mapping']
    emitter = joint_xyz(urdf, sensors['lidar']['frame']) + sensors['lidar']['mount_offset_m']
    imu = joint_xyz(urdf, sensors['imu']['frame'])
    np.testing.assert_allclose(lio['extrinsic_T'], emitter - imu, atol=1e-5)  # 0.01 mm
    np.testing.assert_allclose(lio['extrinsic_R'], np.eye(3).ravel())
