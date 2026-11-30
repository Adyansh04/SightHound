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
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def mounts(sensors: dict) -> list[dict]:
    """Return the static transforms the sensor profile asks for.

    The lidar driver's frame on the URDF's lidar link: under the simulator at the profile's mount
    offset, where the simulated emitter sits (higher, so the trunk mesh does not block it); on the
    robot at the link itself, where the real driver stamps its points. Each camera's colour (and
    aligned depth) frame as realsense2_camera stamps it, on the URDF frame of its mount: the same
    pose, so the URDF frame stays the one to measure; or the profile's optical frame and pose,
    which the driver itself publishes on the robot. The simulator-only cameras (sim_cameras) get
    their frames under the simulator only. Each mount's `on` says when it is published: 'sim',
    'robot' or 'both'.
    """
    lidar = sensors['lidar']
    offset = list(lidar.get('mount_offset_m', (0.0, 0.0, 0.0)))
    found = [
        {
            'name': 'lidar_mount',
            'parent': lidar['frame'],
            'child': lidar['frame_id'],
            'xyz_m': offset if on == 'sim' else [0.0, 0.0, 0.0],
            'rpy_deg': [0, 0, 0],
            'on': on,
        }
        for on in ('sim', 'robot')
    ]
    sim_only = [c['name'] for c in sensors.get('sim_cameras', [])]
    for camera in sensors['cameras'] + sensors.get('sim_cameras', []):
        optical = camera.get('optical')
        found.append(
            {
                'name': f'{camera["name"]}_mount',
                'parent': camera['frame'],
                'child': optical['frame'] if optical else f'{camera["name"]}_color_optical_frame',
                'xyz_m': list(optical['xyz_m']) if optical else [0.0, 0.0, 0.0],
                'rpy_deg': list(optical['rpy_deg']) if optical else [0, 0, 0],
                'on': 'sim' if optical is not None or camera['name'] in sim_only else 'both',
            }
        )
    return found


def mount_node(mount: dict) -> Node:
    """Return the static_transform_publisher of one mount."""
    x, y, z = (str(v) for v in mount['xyz_m'])
    roll, pitch, yaw = (str(math.radians(v)) for v in mount['rpy_deg'])
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=mount['name'],
        condition={
            'sim': IfCondition(LaunchConfiguration('use_sim_time')),
            'robot': UnlessCondition(LaunchConfiguration('use_sim_time')),
        }.get(mount['on']),
        arguments=[
            '--x',
            x,
            '--y',
            y,
            '--z',
            z,
            '--roll',
            roll,
            '--pitch',
            pitch,
            '--yaw',
            yaw,
            '--frame-id',
            mount['parent'],
            '--child-frame-id',
            mount['child'],
        ],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory('sighthound_description'))
    urdf = share / 'urdf' / 'b2.urdf'
    sensors = yaml.safe_load((share / 'config' / 'sensors.yaml').read_text())['sensors']
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                choices=['true', 'false'],
                description='true against the simulator (/clock), false on the robot',
            ),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                output='screen',
                parameters=[
                    {
                        'robot_description': urdf.read_text(),
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                    }
                ],
            ),
            *(mount_node(m) for m in mounts(sensors)),
        ]
    )
