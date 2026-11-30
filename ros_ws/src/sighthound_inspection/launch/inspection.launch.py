"""The evidence recorder: /inspection/capture saves each view of a ladder from every camera of the
sensor profile named in config/evidence_recorder.yaml, and reports on /inspection/events.

    ros2 launch sighthound_inspection inspection.launch.py use_sim_time:=true

The cameras' namespaces come from sighthound_description's config/sensors.yaml, so a camera moved
there is recorded with no change here. The level cameras' depth (to place a label's code in the
map) is lidar_depth's, which sighthound_perception's semantic map starts.
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = Path(get_package_share_directory('sighthound_inspection'))


def recorder(context) -> list:
    description = Path(get_package_share_directory('sighthound_description'))
    profile = description / 'config' / 'sensors.yaml'
    cameras = {c['name']: c for c in yaml.safe_load(profile.read_text())['sensors']['cameras']}
    config = SHARE / 'config' / 'evidence_recorder.yaml'
    names = yaml.safe_load(config.read_text())['evidence_recorder']['ros__parameters']['cameras']
    unknown = [name for name in names if name not in cameras]
    if unknown:
        raise RuntimeError(f'evidence_recorder.yaml names no camera of the profile: {unknown}')
    run_name = LaunchConfiguration('run_name').perform(context)
    return [
        Node(
            package='sighthound_inspection',
            executable='evidence_recorder',
            name='evidence_recorder',
            output='screen',
            parameters=[
                str(config),
                {f'{n}.namespace': cameras[n]['namespace'] for n in names},
                {'use_sim_time': LaunchConfiguration('use_sim_time').perform(context) == 'true'},
                *([{'run_name': run_name}] if run_name else []),
            ],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='true: time from /clock, as in the simulator',
            ),
            DeclareLaunchArgument(
                'run_name',
                default_value='',
                description="The run's folder under runs_dir; empty: the start time",
            ),
            OpaqueFunction(function=recorder),
        ]
    )
