"""Every sensor of the profile sits on a frame of the URDF, and the URDF is the B2's."""

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
URDF = ET.parse(PACKAGE / 'urdf' / 'b2.urdf').getroot()
SENSORS = yaml.safe_load((PACKAGE / 'config' / 'sensors.yaml').read_text())['sensors']
LINKS = {link.get('name') for link in URDF.findall('link')}


def test_every_sensor_frame_is_in_the_urdf():
    frames = [SENSORS['lidar']['frame'], SENSORS['imu']['frame']]
    frames += [camera['frame'] for camera in SENSORS['cameras']]
    assert [f for f in frames if f not in LINKS] == []


def test_the_urdf_has_the_b2s_twelve_motors_and_mass():
    revolute = [j for j in URDF.findall('joint') if j.get('type') == 'revolute']
    mass = sum(
        float(link.find('inertial/mass').get('value'))
        for link in URDF.findall('link')
        if link.find('inertial') is not None
    )
    assert len(revolute) == 12
    assert abs(mass - 74.58) < 0.05


def test_camera_names_and_lidar_beams_are_consistent():
    names = [camera['name'] for camera in SENSORS['cameras']]
    assert len(names) == len(set(names))
    # Two values (spread evenly) or one per beam of the 32-beam profile, top first either way.
    beams = SENSORS['lidar']['elevation_deg']
    assert len(beams) in (2, 32)
    assert all(a > b for a, b in zip(beams, beams[1:]))


def test_a_cameras_optical_frame_is_named_and_placed():
    for camera in SENSORS['cameras']:
        optical = camera.get('optical')
        if optical is not None:
            assert optical['frame'] and len(optical['xyz_m']) == 3, camera['name']
            assert len(optical['rpy_deg']) == 3, camera['name']


def test_a_cameras_depth_noise_overrides_only_the_profiles_keys():
    for camera in SENSORS['cameras']:
        assert set(camera.get('depth_noise', {})) <= set(SENSORS['depth_noise']), camera['name']


def test_every_camera_says_how_the_robot_reads_it():
    for camera in SENSORS['cameras']:
        robot = camera['robot']
        if isinstance(robot, dict):
            stream = robot['b2_stream']
            assert stream['address'] and 0 < int(stream['port']) < 65536, camera['name']
        else:
            assert robot == 'realsense', camera['name']


def test_sim_only_cameras_have_urdf_frames_and_no_driver():
    names = [camera['name'] for camera in SENSORS['cameras']]
    for camera in SENSORS['sim_cameras']:
        assert camera['name'] not in names and 'robot' not in camera, camera['name']
        assert camera['frame'] in LINKS, camera['name']
