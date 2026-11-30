"""canopy's world model on the B2, with a SAM 3.1 detector per depth camera of the sensor profile:
rooms, camera coverage and the semantic map of ladders over the SLAM map; the ladder index, the
map's ladders on /ladders under stable ids, with /ladders/approach to stand to inspect one; and the
ladder localizer, whose /ladders/observe action fits a ladder from close by (/ladders/local).

    ros2 launch sighthound_perception semantic_map.launch.py use_sim_time:=true
    ros2 launch sighthound_perception semantic_map.launch.py world_dir:=/sighthound/data/worlds/site

SAM 3.1 itself (sam3_inference's segment_objects) runs where the GPU is: on the operator's PC at
the venue, in a container of its own in simulation. The cameras are the sensor profile's depth
cameras (sighthound_description's config/sensors.yaml), and the colour cameras listed in
lidar_depth_cameras with depth from the lidar (lidar_depth), so a camera added or moved there is
mapped with no change here.
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

SHARE = Path(get_package_share_directory('sighthound_perception'))


def profile_cameras() -> dict[str, dict]:
    """Return the sensor profile's cameras by name."""
    description = Path(get_package_share_directory('sighthound_description'))
    profile = description / 'config' / 'sensors.yaml'
    return {c['name']: c for c in yaml.safe_load(profile.read_text())['sensors']['cameras']}


def lidar_depth(name: str, namespace: str) -> Node:
    """Return the node that gives a colour camera depth from the lidar, on RealSense's topics."""
    return Node(
        package='sighthound_perception',
        executable='lidar_depth',
        name=f'{name}_lidar_depth',
        output='screen',
        parameters=[str(SHARE / 'config' / 'lidar_depth.yaml')],
        remappings=[
            ('color/camera_info', f'{namespace}/color/camera_info'),
            ('depth/image_raw', f'{namespace}/aligned_depth_to_color/image_raw'),
            ('depth/camera_info', f'{namespace}/aligned_depth_to_color/camera_info'),
            ('points', '/lidar/points'),
        ],
    )


def localizer(cameras: dict[str, dict], lidar: list[str]) -> Node:
    """Return the ladder localizer, its cameras' namespaces taken from the sensor profile."""
    config = SHARE / 'config' / 'ladder_localizer.yaml'
    names = yaml.safe_load(config.read_text())['ladder_localizer']['ros__parameters']['cameras']
    unknown = [name for name in names if name not in cameras]
    if unknown:
        raise RuntimeError(f'ladder_localizer.yaml names no camera of the profile: {unknown}')
    no_depth = [n for n in names if not cameras[n].get('depth') and n not in lidar]
    if no_depth:
        raise RuntimeError(f'ladder_localizer cameras without depth or lidar_depth: {no_depth}')
    return Node(
        package='sighthound_perception',
        executable='ladder_localizer',
        name='ladder_localizer',
        output='screen',
        parameters=[
            str(SHARE / 'config' / 'stance.yaml'),
            str(config),
            {f'{n}.namespace': cameras[n]['namespace'] for n in names},
        ],
    )


def world_model(context: LaunchContext) -> list:
    """Return the stack: the lidar depth nodes, canopy, the ladder index and the localizer."""
    cameras = profile_cameras()
    lidar = [
        name
        for name in LaunchConfiguration('lidar_depth_cameras').perform(context).split(',')
        if name and name != 'none'
    ]
    unknown = [name for name in lidar if name not in cameras]
    if unknown:
        raise RuntimeError(f'lidar_depth_cameras names no camera of the profile: {unknown}')
    # The ladder ids are kept with the world, so a resumed run names its ladders as before.
    world_dir = LaunchConfiguration('world_dir').perform(context)
    ids_file = str(Path(world_dir) / 'ladder_ids.txt') if world_dir else ''
    if world_dir:
        Path(world_dir).mkdir(parents=True, exist_ok=True)
    mapped = [c for c in cameras.values() if c.get('depth')] + [cameras[name] for name in lidar]
    return [
        GroupAction(
            [
                # First: it applies to the nodes started after it.
                SetParameter(
                    'use_sim_time', LaunchConfiguration('use_sim_time').perform(context) == 'true'
                ),
                *(lidar_depth(name, cameras[name]['namespace']) for name in lidar),
                IncludeLaunchDescription(
                    str(
                        Path(get_package_share_directory('canopy'))
                        / 'launch'
                        / 'world_model.launch.py'
                    ),
                    condition=IfCondition(LaunchConfiguration('world_model')),
                    launch_arguments={
                        'world_dir': LaunchConfiguration('world_dir'),
                        'cameras': ','.join(f'{c["name"]}={c["namespace"]}' for c in mapped),
                        'detector': 'true',
                        'detector_params': str(SHARE / 'config' / 'detector.yaml'),
                        'params_file': str(SHARE / 'config' / 'world_model.yaml'),
                        # The interface contract's odometry, and the cloud with the B2's body
                        # removed.
                        'odom_topic': '/odom',
                        'cloud_topic': '/lidar/points',
                        'map_topic': '/map',
                    }.items(),
                ),
                Node(
                    package='sighthound_perception',
                    executable='ladder_index',
                    name='ladders',
                    output='screen',
                    parameters=[
                        str(SHARE / 'config' / 'stance.yaml'),
                        str(SHARE / 'config' / 'ladder_index.yaml'),
                        {'ids_file': ids_file},
                    ],
                ),
                localizer(cameras, lidar),
            ]
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Return the launch description with its arguments; the nodes follow from them."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='true: time from /clock, as in the simulator',
            ),
            DeclareLaunchArgument(
                'lidar_depth_cameras',
                default_value='front_optical',
                description='Colour cameras of the sensor profile mapped with depth '
                "from the lidar (comma-separated); 'none' or empty for "
                'none',
            ),
            DeclareLaunchArgument(
                'world_model',
                default_value='true',
                choices=['true', 'false'],
                description="false leaves canopy's world model out: /canopy/objects "
                'then comes from elsewhere (tests/sim/localize_gate.py)',
            ),
            DeclareLaunchArgument(
                'world_dir',
                default_value='',
                description='Where the world (rooms, objects, coverage and the map '
                'they were built on) is saved and resumed from; empty '
                'keeps it in memory',
            ),
            OpaqueFunction(function=world_model),
        ]
    )
