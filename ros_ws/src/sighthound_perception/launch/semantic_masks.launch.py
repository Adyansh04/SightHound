"""SAM 3.1's classes in the RGB-D cameras of the sensor profile, for Nav2's semantic layer.

    ros2 launch sighthound_perception semantic_masks.launch.py use_sim_time:=true

Each camera of config/semantic_masks.yaml, a depth camera of sighthound_description's
config/sensors.yaml, is read under its namespace from there; ~/<camera>/label_mask,
~/<camera>/points and ~/label_info go to the costmaps' semantic_segmentation_layer
(sighthound_navigation's config/nav2_semantic.yaml). SAM 3.1's segment_objects service must be
up (sam3_inference).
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
    """Return the cameras of semantic_masks.yaml with their namespaces in the sensor profile."""
    description = Path(get_package_share_directory('sighthound_description'))
    profile = yaml.safe_load((description / 'config' / 'sensors.yaml').read_text())['sensors']
    depth = {c['name']: c['namespace'] for c in profile['cameras'] if c.get('depth')}
    config = yaml.safe_load((SHARE / 'config' / 'semantic_masks.yaml').read_text())
    names = config['semantic_masks']['ros__parameters']['cameras']
    unknown = [name for name in names if name not in depth]
    if unknown:
        raise RuntimeError(f'semantic_masks.yaml names no depth camera of the profile: {unknown}')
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
                executable='semantic_masks',
                name='semantic_masks',
                output='screen',
                parameters=[
                    str(SHARE / 'config' / 'semantic_masks.yaml'),
                    {
                        'cameras': list(cameras),
                        **per_camera,
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                    },
                ],
            ),
        ]
    )
