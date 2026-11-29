"""A recording session: a bag of one profile's topics (config/record.yaml), the snapshot node
writing beside it, and the remote's buttons for snapshots, marks and postures. Everything goes into
<out>/<profile>_<date-time>/ (bag/, snapshots/, session.yaml).

    ros2 launch sighthound_dataset record.launch.py profile:=gait
    ros2 launch sighthound_dataset record.launch.py profile:=ladder \\
        cameras:=front_optical,top_depth
"""

import time
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share() -> Path:
    """Return this package's share folder."""
    return Path(get_package_share_directory('sighthound_dataset'))


def sensors() -> dict:
    """Return the sensor profile (sighthound_description's config/sensors.yaml)."""
    path = Path(get_package_share_directory('sighthound_description')) / 'config' / 'sensors.yaml'
    return yaml.safe_load(path.read_text())['sensors']


def record_config() -> dict:
    """Return config/record.yaml."""
    return yaml.safe_load((share() / 'config' / 'record.yaml').read_text())


def topics(config: dict, profile_sensors: dict, profile: str, cameras: list[str]) -> list[str]:
    """Return a profile's topics, its groups expanded from config/record.yaml and the sensors."""
    if profile not in config['profiles']:
        raise RuntimeError(f"profile {profile!r} not among {sorted(config['profiles'])}")
    names = [c['name'] for c in profile_sensors['cameras']]
    unknown = [c for c in cameras if c not in names]
    if unknown:
        raise RuntimeError(f'cameras {unknown} not in the sensor profile {names}')
    out: list[str] = []
    for group in config['profiles'][profile]:
        if group == 'lidar':
            out += [profile_sensors['lidar']['topic'], '/lidar/points']
        elif group == 'lidar_raw':
            out += [profile_sensors['lidar']['topic']]
        elif group in ('cameras', 'camera_info'):
            images = group == 'cameras'
            for c in profile_sensors['cameras']:
                if cameras and c['name'] not in cameras:
                    continue
                ns = c['namespace']
                out += [f'{ns}/color/image_raw'] * images + [f'{ns}/color/camera_info']
                if c['depth']:
                    out += [f'{ns}/aligned_depth_to_color/image_raw'] * images + [
                        f'{ns}/aligned_depth_to_color/camera_info'
                    ]
        else:
            out += config['groups'][group]
    return list(dict.fromkeys(out))


def session(context) -> list:
    profile = LaunchConfiguration('profile').perform(context)
    cameras = [c for c in LaunchConfiguration('cameras').perform(context).split(',') if c]
    folder = Path(LaunchConfiguration('out').perform(context)) / (
        f'{profile}_{time.strftime("%Y%m%d_%H%M%S")}'
    )
    folder.mkdir(parents=True, exist_ok=False)
    recorded = topics(record_config(), sensors(), profile, cameras)
    (folder / 'session.yaml').write_text(
        yaml.safe_dump(
            {
                'profile': profile,
                'cameras': cameras or 'all',
                'topics': recorded,
                'started': time.strftime('%Y-%m-%d %H:%M:%S'),
            },
            sort_keys=False,
        )
    )
    remote = share() / 'config' / 'remote_actions.yaml'
    sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    clock = ['--use-sim-time'] if sim_time else []
    return [
        LogInfo(msg=f'Recording {profile} ({len(recorded)} topics) into {folder}'),
        Node(
            package='sighthound_dataset',
            executable='snapshot',
            name='snapshot',
            output='screen',
            parameters=[
                str(share() / 'config' / 'snapshot.yaml'),
                {
                    'out_dir': str(folder / 'snapshots'),
                    'cameras': cameras or [''],
                    'use_sim_time': sim_time,
                },
            ],
        ),
        Node(
            package='sighthound_dataset',
            executable='remote_actions',
            name='remote_actions',
            output='screen',
            condition=IfCondition(LaunchConfiguration('remote')),
            parameters=[
                str(remote),
                {'source': LaunchConfiguration('remote_source'), 'use_sim_time': sim_time},
            ],
        ),
        # mcap with its own zstd chunks; split at 4 GB so one file never holds a whole session.
        ExecuteProcess(
            cmd=[
                'ros2',
                'bag',
                'record',
                '-s',
                'mcap',
                '--storage-preset-profile',
                'zstd_fast',
                '--max-bag-size',
                '4000000000',
                *clock,
                '-o',
                str(folder / 'bag'),
                *recorded,
            ],
            output='screen',
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'profile',
                default_value='gait',
                choices=list(record_config()['profiles']),
                description='What to record (config/record.yaml): gait is the '
                "robot's state, mapping adds the lidar, sensors and "
                'ladder add every camera raw, replay is the raw sensors '
                'alone, to replay into the stack',
            ),
            DeclareLaunchArgument(
                'cameras',
                default_value='',
                description='Comma-separated camera names of the sensor profile to '
                'record and snapshot; empty for all',
            ),
            DeclareLaunchArgument(
                'out',
                default_value='data/recordings',
                description='Where the session folder is made (relative to the working directory)',
            ),
            DeclareLaunchArgument(
                'remote',
                default_value='true',
                choices=['true', 'false'],
                description="Run actions on the Unitree remote's buttons",
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description="true: the simulator's clock, for the bag and the nodes",
            ),
            DeclareLaunchArgument(
                'remote_source',
                default_value='auto',
                choices=['auto', 'wirelesscontroller', 'lowstate'],
                description="Where the remote's buttons come from: auto takes LowState's packet "
                'once it carries the remote (the B2, both controllers), else /wirelesscontroller '
                '(the simulator)',
            ),
            OpaqueFunction(function=session),
        ]
    )
