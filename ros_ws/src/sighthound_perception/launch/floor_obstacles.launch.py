"""Low obstacles from the depth cameras of the sensor profile, for the costmaps' depth layer.

    ros2 launch sighthound_perception floor_obstacles.launch.py use_sim_time:=true

Each camera of config/floor_obstacles.yaml, a depth camera of sighthound_description's
config/sensors.yaml, is read under its namespace from there; ~/<camera>/obstacles and
~/<camera>/floor go to sighthound_navigation's depth_layer.
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = Path(get_package_share_directory('sighthound_perception'))


def depth_cameras() -> dict[str, str]:
    """Return the cameras of floor_obstacles.yaml with their namespaces in the sensor profile."""
    description = Path(get_package_share_directory('sighthound_description'))
    profile = yaml.safe_load((description / 'config' / 'sensors.yaml').read_text())['sensors']
    depth = {c['name']: c['namespace'] for c in profile['cameras'] if c.get('depth')}
    config = yaml.safe_load((SHARE / 'config' / 'floor_obstacles.yaml').read_text())
    names = config['floor_obstacles']['ros__parameters']['cameras']
    unknown = [name for name in names if name not in depth]
    if unknown:
        raise RuntimeError(f'floor_obstacles.yaml names no depth camera of the profile: {unknown}')
    return {name: depth[name] for name in names}


def generate_launch_description() -> LaunchDescription:
    """Return the launch description: the node with each camera's namespace from the profile."""
    cameras = depth_cameras()
    per_camera = {f'{name}.namespace': namespace for name, namespace in cameras.items()}
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                choices=['true', 'false'],
                description='true: time from /clock (simulator); false: the robot',
            ),
            Node(
                package='sighthound_perception',
                executable='floor_obstacles',
                name='floor_obstacles',
                output='screen',
                parameters=[
                    str(SHARE / 'config' / 'floor_obstacles.yaml'),
                    {
                        'cameras': list(cameras),
                        **per_camera,
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                    },
                ],
            ),
        ]
    )
