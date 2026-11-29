"""Publishes the B2's TF: the URDF (robot_state_publisher), the lidar driver's frame on it (the
sensor profile's mount offset) and each camera's optical frame as its driver names it: on the
camera's URDF frame, which is already optical (z forward), as <name>_color_optical_frame, or, for
a camera whose profile entry gives `optical`, the driver's own frame at its pose there, in
simulation only (on the robot the driver publishes it).

    ros2 launch sighthound_description description.launch.py use_sim_time:=true
"""

import math
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory('sighthound_description'))
    urdf = share / 'urdf' / 'b2.urdf'
    sensors = yaml.safe_load((share / 'config' / 'sensors.yaml').read_text())['sensors']
    lidar = sensors['lidar']
    # The lidar driver's frame on the URDF's lidar link, at the profile's mount offset.
    x, y, z = (str(v) for v in lidar.get('mount_offset_m', (0.0, 0.0, 0.0)))
    # Each camera's colour (and aligned depth) frame as realsense2_camera stamps it, on the URDF
    # frame of its mount: the same pose, so the URDF frame stays the one to measure; or the
    # profile's optical frame and pose, which the driver itself publishes on the robot.
    cameras = []
    # The simulator-only cameras (sim_cameras) get their frames under the simulator only.
    sim_only = [c['name'] for c in sensors.get('sim_cameras', [])]
    for camera in sensors['cameras'] + sensors.get('sim_cameras', []):
        optical = camera.get('optical')
        if optical is None:
            cameras.append(Node(
                package='tf2_ros', executable='static_transform_publisher',
                name=f'{camera["name"]}_mount',
                condition=IfCondition(LaunchConfiguration('use_sim_time'))
                if camera['name'] in sim_only else None,
                arguments=['--frame-id', camera['frame'],
                           '--child-frame-id', f'{camera["name"]}_color_optical_frame'],
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))
            continue
        x, y, z = (str(v) for v in optical['xyz_m'])
        roll, pitch, yaw = (str(math.radians(v)) for v in optical['rpy_deg'])
        cameras.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'{camera["name"]}_mount', condition=IfCondition(LaunchConfiguration('use_sim_time')),
            arguments=['--x', x, '--y', y, '--z', z, '--roll', roll, '--pitch', pitch,
                       '--yaw', yaw, '--frame-id', camera['frame'],
                       '--child-frame-id', optical['frame']],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false'],
                              description='true against the simulator (/clock), false on the robot'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': urdf.read_text(),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='lidar_mount',
             arguments=['--x', x, '--y', y, '--z', z, '--frame-id', lidar['frame'],
                        '--child-frame-id', lidar['frame_id']],
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]),
        *cameras,
    ])
